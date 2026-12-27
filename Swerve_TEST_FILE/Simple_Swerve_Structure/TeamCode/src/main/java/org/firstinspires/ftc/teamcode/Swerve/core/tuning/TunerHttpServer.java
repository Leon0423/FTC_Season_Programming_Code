package org.firstinspires.ftc.teamcode.Swerve.core.tuning;

import org.json.JSONException;

import java.io.BufferedInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.SocketTimeoutException;
import java.net.URLDecoder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * 極簡 HTTP 伺服器（調參 OpMode 用），回應是 JSON 或調參網頁
 *
 * * 最重要的要求：不管別的連線怎麼卡，STOP 都要馬上送得到
 *   - 每條連線交給執行緒池裡的一條執行緒，慢的連線不會擋住別人
 *   - 最多同時 kMaxOpenConnections 條；滿了就關掉最舊的，新的一定進得來
 *   - 連上來卻 kIdleTimeoutMs 沒送資料 → 關掉（瀏覽器預先開的空連線、Wi-Fi 斷線剩下的半條連線）
 *   - 一條連線最久 kConnectionLimitMs：對方不收資料時寫入會一直卡住，只能從外面關掉它
 *
 * ! Handler 在「HTTP 執行緒」被呼叫，而且可能同時有好幾條：
 * ! 不可以在裡面直接操作硬體，要把命令丟給 OpMode 主迴圈執行
 *
 * 檔案分區：
 *   1. 介面與回應類別
 *   2. 欄位
 *   3. 建構子
 *   4. 啟動 / 停止
 *   5. 接受連線與連線數管理
 *   6. 處理一個請求
 *   7. 工具方法
 */
public class TunerHttpServer {

    // =====================================================================
    // 1. 介面與回應類別
    // =====================================================================

    /** 請求處理器：回傳要送回去的回應；丟出 IllegalArgumentException / JSONException 會變成 400 */
    public interface Handler {
        Response handle(String method, String path, Map<String, String> query, String body)
                throws Exception;
    }

    /** HTTP 回應 */
    public static final class Response {
        final int status;
        final String contentType;
        final byte[] body;

        private Response(int status, String contentType, byte[] body) {
            this.status = status;
            this.contentType = contentType;
            this.body = body;
        }

        public static Response ok(String json) {
            return new Response(200, "application/json", json.getBytes(StandardCharsets.UTF_8));
        }

        /** 網頁檔案；contentType 例如 "text/html" */
        public static Response file(String contentType, byte[] content) {
            return new Response(200, contentType, content);
        }

        public static Response error(int status, String message) {
            String json = "{\"ok\":false,\"error\":" + quote(message) + "}";
            return new Response(status, "application/json", json.getBytes(StandardCharsets.UTF_8));
        }
    }

    // =====================================================================
    // 2. 欄位
    // =====================================================================

    private static final int kMaxOpenConnections = 10;    // 同時開著的連線數上限
    private static final int kWorkerThreads = 12;         // ! 要比連線上限多：全部連線都卡住時，新連線仍有執行緒可用
    private static final int kIdleTimeoutMs = 500;        // 單位 ms：等不到下一個位元組的上限
    private static final int kRequestLimitMs = 2000;      // 單位 ms：收完整個請求的上限（防一個字一個字慢慢送）
    private static final int kConnectionLimitMs = 10_000; // 單位 ms：一條連線的總時限（含送出結果）
    private static final int kMaxLineBytes = 8192;        // 單行標頭上限
    private static final int kMaxBodyBytes = 64 * 1024;   // 請求內容上限

    private final int port;
    private final Handler handler;
    private final List<Connection> open = new ArrayList<>();   // 舊的在前面；讀寫都要 synchronized (open)
    private ServerSocket serverSocket;
    private ExecutorService workers;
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
        serverSocket.setSoTimeout(kIdleTimeoutMs);   // accept 定時醒來，順便清掉超過總時限的連線
        workers = Executors.newFixedThreadPool(kWorkerThreads, task -> daemonThread(task, "TunerHttp"));
        running = true;
        daemonThread(this::acceptLoop, "TunerHttpAccept").start();
    }

    /** 關閉伺服器與所有連線（OpMode 結束時一定要呼叫，不然下次會綁不到 port） */
    public void stop() {
        running = false;
        try {
            if (serverSocket != null) serverSocket.close();
        } catch (IOException ignored) {
            // 關閉失敗不影響 OpMode 結束
        }
        // ! 執行緒卡在讀寫 socket 時，只有關掉 socket 才叫得醒，shutdownNow() 沒有用
        synchronized (open) {
            for (Connection connection : open) connection.close();
            open.clear();
        }
        if (workers != null) workers.shutdownNow();
    }

    // =====================================================================
    // 5. 接受連線與連線數管理
    // =====================================================================

    /** 一條開著的連線 */
    private static final class Connection {
        final Socket socket;
        final long openedNanos = System.nanoTime();
        volatile boolean serving = false;   // true = 請求已經收完，正在處理或送結果

        Connection(Socket socket) {
            this.socket = socket;
        }

        double ageMs() {
            return (System.nanoTime() - openedNanos) / 1e6;
        }

        /** true = 請求還沒收完，而且現在也沒有新資料 */
        boolean isSilent() {
            try {
                return !serving && socket.getInputStream().available() == 0;
            } catch (IOException e) {
                return true;
            }
        }

        void close() {
            try {
                socket.close();
            } catch (IOException ignored) {
                // 已經關了
            }
        }
    }

    private void acceptLoop() {
        while (running) {
            Socket socket = null;
            try {
                socket = serverSocket.accept();
            } catch (SocketTimeoutException e) {
                // 這段時間沒人連線：往下清理舊連線
            } catch (IOException e) {
                continue;   // stop() 關掉 serverSocket 時會走到這裡，while 條件會結束迴圈
            }
            closeExpired();
            if (socket == null) continue;

            Connection connection = new Connection(socket);
            synchronized (open) {
                if (open.size() >= kMaxOpenConnections) makeRoom();
                open.add(connection);
            }
            try {
                workers.execute(() -> serve(connection));
            } catch (RuntimeException e) {
                closeAndForget(connection);   // 正在 stop()
            }
        }
    }

    /** 連線滿了：先關「連上來卻沒在送資料」裡最舊的；都有在送就關最舊的 */
    private void makeRoom() {
        Connection victim = open.get(0);
        for (Connection connection : open) {
            if (connection.isSilent()) {
                victim = connection;
                break;
            }
        }
        victim.close();
        open.remove(victim);
    }

    /** 關掉超過總時限的連線 */
    private void closeExpired() {
        synchronized (open) {
            for (int i = open.size() - 1; i >= 0; i--) {
                if (open.get(i).ageMs() > kConnectionLimitMs) open.remove(i).close();
            }
        }
    }

    private void closeAndForget(Connection connection) {
        connection.close();
        synchronized (open) {
            open.remove(connection);
        }
    }

    /**
     * 處理一條連線
     * ! 例外不可以往外丟：未捕捉的例外可能讓整個 Robot Controller App 關掉
     */
    private void serve(Connection connection) {
        try {
            connection.socket.setSoTimeout(kIdleTimeoutMs);
            handleConnection(connection);
        } catch (IOException | RuntimeException ignored) {
            // 對方斷線、逾時或被 makeRoom() 關掉：丟掉這條連線就好
        } finally {
            closeAndForget(connection);
        }
    }

    // =====================================================================
    // 6. 處理一個請求
    // =====================================================================

    private void handleConnection(Connection connection) throws IOException {
        InputStream in = new BufferedInputStream(connection.socket.getInputStream());
        OutputStream out = connection.socket.getOutputStream();

        // 6-1 請求行：METHOD /path?query HTTP/1.1
        String requestLine = readLine(in, connection);
        if (requestLine == null) return;   // 連上來又走掉，不用回
        String[] parts = requestLine.split(" ");
        if (parts.length < 2) {
            writeResponse(out, Response.error(400, "請求格式錯誤"));
            return;
        }
        String method = parts[0].toUpperCase();
        String target = parts[1];

        // 6-2 標頭：Content-Length（不是數字 → -1）、Host、Origin
        int contentLength = 0;
        String host = "", origin = "";
        String line;
        while ((line = readLine(in, connection)) != null && !line.isEmpty()) {
            int colon = line.indexOf(':');
            if (colon <= 0) continue;
            String name = line.substring(0, colon).trim(), value = line.substring(colon + 1).trim();
            if (name.equalsIgnoreCase("Content-Length")) contentLength = parseLength(value);
            if (name.equalsIgnoreCase("Host")) host = value;
            if (name.equalsIgnoreCase("Origin")) origin = value;
        }
        if (!isOwnPage(host, origin)) {
            writeResponse(out, Response.error(403, "只能從調參網頁使用"));
            return;
        }
        if (contentLength < 0 || contentLength > kMaxBodyBytes) {
            writeResponse(out, Response.error(400, "Content-Length 要在 0 ~ " + kMaxBodyBytes));
            return;
        }

        // 6-3 內容
        byte[] bodyBytes = new byte[contentLength];
        int read = 0;
        while (read < contentLength) {
            checkRequestTime(connection);
            int n = in.read(bodyBytes, read, contentLength - read);
            if (n < 0) return;   // ! 還沒送完就斷線：不可以拿半個請求去執行
            read += n;
        }
        String body = new String(bodyBytes, StandardCharsets.UTF_8);
        connection.serving = true;

        // 6-4 拆路徑與參數
        String path = target;
        Map<String, String> query = new HashMap<>();
        int q = target.indexOf('?');
        if (q >= 0) {
            path = target.substring(0, q);
            parseQuery(target.substring(q + 1), query);
        }

        // 6-5 交給 Handler：參數或 JSON 有錯是對方的問題（400），其他是程式的問題（500）
        Response response;
        try {
            response = handler.handle(method, path, query, body);
        } catch (IllegalArgumentException | JSONException | StackOverflowError e) {
            // * StackOverflowError：JSON 括號包太多層
            response = Response.error(400, "內容有錯：" + e.getMessage());
        } catch (Exception e) {
            response = Response.error(500, e.toString());
        }
        writeResponse(out, response);
    }

    /**
     * ! 電腦同時開著的其他網站也能對這個位址送要求，會讓車子動：只收自己網頁送的
     * 網址用 IP 或 localhost 才算（別人的網域可以偷偷指到這裡）；沒有 Origin = 不是別的網頁送的
     */
    private static boolean isOwnPage(String host, String origin) {
        boolean direct = host.isEmpty() || host.matches("(localhost|[0-9.]+)(:[0-9]+)?");
        return direct && (origin.isEmpty() || origin.equals("http://" + host));
    }

    private static void writeResponse(OutputStream out, Response response) throws IOException {
        String header = "HTTP/1.1 " + response.status + " " + statusText(response.status) + "\r\n"
                + "Content-Type: " + response.contentType + "; charset=utf-8\r\n"
                + "Content-Length: " + response.body.length + "\r\n"
                + "Cache-Control: no-store\r\n"
                + "Connection: close\r\n\r\n";
        out.write(header.getBytes(StandardCharsets.US_ASCII));
        out.write(response.body);
        out.flush();
    }

    // =====================================================================
    // 7. 工具方法
    // =====================================================================

    private static Thread daemonThread(Runnable task, String name) {
        Thread thread = new Thread(task, name);
        thread.setDaemon(true);
        return thread;
    }

    /** 收請求花太久就放棄這條連線（對方每次都送一點點時，單次讀取的逾時擋不住） */
    private static void checkRequestTime(Connection connection) throws IOException {
        if (connection.ageMs() > kRequestLimitMs) throw new IOException("request too slow");
    }

    /** 讀一行（到 \n 為止，去掉 \r），連線關閉回傳 null */
    private static String readLine(InputStream in, Connection connection) throws IOException {
        ByteArrayOutputStream buffer = new ByteArrayOutputStream();
        int b;
        while ((b = in.read()) != -1) {
            if (b == '\n') break;
            if (b != '\r') buffer.write(b);
            if (buffer.size() > kMaxLineBytes) throw new IOException("header line too long");
            checkRequestTime(connection);
        }
        if (b == -1 && buffer.size() == 0) return null;
        return buffer.toString("UTF-8");
    }

    /** Content-Length 文字 → 數字；不是數字回傳 -1 */
    private static int parseLength(String text) {
        try {
            return Integer.parseInt(text);
        } catch (NumberFormatException e) {
            return -1;
        }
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
            case 400: return "Bad Request";
            case 404: return "Not Found";
            case 409: return "Conflict";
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
