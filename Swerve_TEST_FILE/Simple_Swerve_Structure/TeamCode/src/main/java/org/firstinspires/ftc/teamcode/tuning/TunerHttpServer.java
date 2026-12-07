package org.firstinspires.ftc.teamcode.tuning;

import java.io.BufferedInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.URLDecoder;
import java.nio.charset.StandardCharsets;
import java.util.HashMap;
import java.util.Map;

/**
 * 極簡 HTTP 伺服器（給 PIDF 即時調參用）
 *
 *   在背景執行緒接受連線，一次處理一個請求，回應 JSON。
 *   請求量很少（儀表板輪詢 + 電腦端腳本），不需要執行緒池。
 *   每個回應都帶 CORS 標頭，瀏覽器從別的網址也能直接讀取。
 *
 * ! Handler 是在「HTTP 執行緒」被呼叫，不可以在裡面直接操作硬體，
 * ! 要把命令丟給 OpMode 主迴圈執行。
 *
 * 檔案分區：
 *   1. 介面與回應類別
 *   2. 欄位
 *   3. 建構子
 *   4. 啟動 / 停止
 *   5. 連線處理
 *   6. 工具方法
 */
public class TunerHttpServer {

    // =====================================================================
    // 1. 介面與回應類別
    // =====================================================================

    /** 請求處理器：回傳要送回去的回應 */
    public interface Handler {
        Response handle(String method, String path, Map<String, String> query, String body)
                throws Exception;
    }

    /** HTTP 回應（內容一律是 JSON） */
    public static final class Response {
        public final int status;
        public final String body;

        public Response(int status, String body) {
            this.status = status;
            this.body = body;
        }

        public static Response ok(String json) {
            return new Response(200, json);
        }

        public static Response error(int status, String message) {
            return new Response(status, "{\"ok\":false,\"error\":" + quote(message) + "}");
        }
    }

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    private static final int kSocketTimeoutMs = 2000;    // 單位 ms：讀取請求的逾時
    private static final int kMaxLineBytes = 8192;       // 單行標頭上限
    private static final int kMaxBodyBytes = 64 * 1024;  // 請求內容上限

    private final int port;
    private final Handler handler;
    private ServerSocket serverSocket;
    private Thread thread;
    private volatile boolean running = false;

    // =====================================================================
    // 3. 建構子
    // =====================================================================

    public TunerHttpServer(int port, Handler handler) {
        this.port = port;
        this.handler = handler;
    }

    // =====================================================================
    // 4. 啟動 / 停止
    // =====================================================================

    /** 綁定連接埠並在背景開始接受連線 */
    public void start() throws IOException {
        serverSocket = new ServerSocket();
        serverSocket.setReuseAddress(true);   // * OpMode 重開時可以馬上再綁同一個 port
        serverSocket.bind(new InetSocketAddress(port));
        running = true;
        thread = new Thread(this::acceptLoop, "PidfTunerHttp");
        thread.setDaemon(true);
        thread.start();
    }

    /** 關閉伺服器（OpMode 結束時一定要呼叫，不然下次會綁不到 port） */
    public void stop() {
        running = false;
        try {
            if (serverSocket != null) serverSocket.close();
        } catch (IOException ignored) {
            // 關閉失敗不影響 OpMode 結束
        }
    }

    // =====================================================================
    // 5. 連線處理
    // =====================================================================

    private void acceptLoop() {
        while (running) {
            try (Socket socket = serverSocket.accept()) {
                socket.setSoTimeout(kSocketTimeoutMs);
                handleConnection(socket);
            } catch (IOException e) {
                if (!running) break;   // stop() 關掉 socket 時會丟例外，正常結束
            }
        }
    }

    private void handleConnection(Socket socket) throws IOException {
        InputStream in = new BufferedInputStream(socket.getInputStream());

        // 5-1 請求行：METHOD /path?query HTTP/1.1
        String requestLine = readLine(in);
        if (requestLine == null || requestLine.isEmpty()) return;
        String[] parts = requestLine.split(" ");
        if (parts.length < 2) return;
        String method = parts[0].toUpperCase();
        String target = parts[1];

        // 5-2 標頭：只需要 Content-Length
        int contentLength = 0;
        String line;
        while ((line = readLine(in)) != null && !line.isEmpty()) {
            int colon = line.indexOf(':');
            if (colon > 0 && line.substring(0, colon).trim().equalsIgnoreCase("Content-Length")) {
                contentLength = Integer.parseInt(line.substring(colon + 1).trim());
            }
        }
        if (contentLength < 0 || contentLength > kMaxBodyBytes) {
            writeResponse(socket.getOutputStream(), Response.error(413, "body too large"));
            return;
        }

        // 5-3 內容
        byte[] bodyBytes = new byte[contentLength];
        int read = 0;
        while (read < contentLength) {
            int n = in.read(bodyBytes, read, contentLength - read);
            if (n < 0) break;
            read += n;
        }
        String body = new String(bodyBytes, 0, read, StandardCharsets.UTF_8);

        // 5-4 拆路徑與參數
        String path = target;
        Map<String, String> query = new HashMap<>();
        int q = target.indexOf('?');
        if (q >= 0) {
            path = target.substring(0, q);
            parseQuery(target.substring(q + 1), query);
        }

        // 5-5 交給 Handler（OPTIONS 是瀏覽器 CORS 預檢，直接回 204）
        Response response;
        if (method.equals("OPTIONS")) {
            response = new Response(204, "");
        } else {
            try {
                response = handler.handle(method, path, query, body);
            } catch (Exception e) {
                response = Response.error(500, e.toString());
            }
        }
        writeResponse(socket.getOutputStream(), response);
    }

    private static void writeResponse(OutputStream out, Response response) throws IOException {
        byte[] body = response.body.getBytes(StandardCharsets.UTF_8);
        String header = "HTTP/1.1 " + response.status + " " + statusText(response.status) + "\r\n"
                + "Content-Type: application/json; charset=utf-8\r\n"
                + "Content-Length: " + body.length + "\r\n"
                + "Access-Control-Allow-Origin: *\r\n"
                + "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
                + "Access-Control-Allow-Headers: Content-Type\r\n"
                + "Cache-Control: no-store\r\n"
                + "Connection: close\r\n\r\n";
        out.write(header.getBytes(StandardCharsets.US_ASCII));
        out.write(body);
        out.flush();
    }

    // =====================================================================
    // 6. 工具方法
    // =====================================================================

    /** 讀一行（到 \n 為止，去掉 \r），連線關閉回傳 null */
    private static String readLine(InputStream in) throws IOException {
        ByteArrayOutputStream buffer = new ByteArrayOutputStream();
        int b;
        while ((b = in.read()) != -1) {
            if (b == '\n') break;
            if (b != '\r') buffer.write(b);
            if (buffer.size() > kMaxLineBytes) throw new IOException("header line too long");
        }
        if (b == -1 && buffer.size() == 0) return null;
        return buffer.toString("UTF-8");
    }

    private static void parseQuery(String raw, Map<String, String> out) {
        for (String pair : raw.split("&")) {
            if (pair.isEmpty()) continue;
            int eq = pair.indexOf('=');
            try {
                String key = URLDecoder.decode(eq >= 0 ? pair.substring(0, eq) : pair, "UTF-8");
                String value = eq >= 0 ? URLDecoder.decode(pair.substring(eq + 1), "UTF-8") : "";
                out.put(key, value);
            } catch (Exception ignored) {
                // 格式錯的參數直接忽略
            }
        }
    }

    private static String statusText(int status) {
        switch (status) {
            case 200: return "OK";
            case 204: return "No Content";
            case 400: return "Bad Request";
            case 404: return "Not Found";
            case 409: return "Conflict";
            case 413: return "Payload Too Large";
            default:  return "Error";
        }
    }

    /** 把字串轉成 JSON 字串（含引號與跳脫） */
    public static String quote(String s) {
        StringBuilder sb = new StringBuilder("\"");
        for (char c : s.toCharArray()) {
            switch (c) {
                case '"':  sb.append("\\\""); break;
                case '\\': sb.append("\\\\"); break;
                case '\n': sb.append("\\n"); break;
                case '\r': sb.append("\\r"); break;
                case '\t': sb.append("\\t"); break;
                default:
                    if (c < 0x20) sb.append(String.format("\\u%04x", (int) c));
                    else sb.append(c);
            }
        }
        return sb.append('"').toString();
    }
}
