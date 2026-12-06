package org.firstinspires.ftc.teamcode.Swerve.SolversLib.util;

/**
 * 精簡版矩陣類別，用來取代 EJML 的 org.ejml.simple.SimpleMatrix。
 * 只實作 SolversLib（Kinematics、Spline）實際用到的方法，純 Java、無外部依賴、Java 8 可編譯。
 *
 * 分區目錄：
 *   1. 欄位
 *   2. 建構子
 *   3. 讀取
 *   4. 寫入
 *   5. 矩陣運算
 *   6. 內部計算
 *   7. 工具方法
 */
public class SimpleMatrix {

    // =====================================================================
    // 1. 欄位
    // =====================================================================

    private final int numRows;
    private final int numCols;
    // 以列為主（row-major）儲存：index = row * numCols + col
    private final double[] data;

    // =====================================================================
    // 2. 建構子
    // =====================================================================

    /** 建立全部為 0 的 rows x cols 矩陣 */
    public SimpleMatrix(int numRows, int numCols) {
        if (numRows <= 0 || numCols <= 0) {
            throw new IllegalArgumentException("矩陣大小必須大於 0");
        }
        this.numRows = numRows;
        this.numCols = numCols;
        this.data = new double[numRows * numCols];
    }

    /**
     * 用一維陣列建立矩陣（與 EJML 同樣的參數順序）
     *
     * @param rowMajor true 表示 values 以列為主排列，false 表示以行為主排列
     */
    public SimpleMatrix(int numRows, int numCols, boolean rowMajor, double... values) {
        this(numRows, numCols);
        if (values.length != numRows * numCols) {
            throw new IllegalArgumentException("資料長度與矩陣大小不符");
        }
        for (int r = 0; r < numRows; r++) {
            for (int c = 0; c < numCols; c++) {
                set(r, c, rowMajor ? values[r * numCols + c] : values[c * numRows + r]);
            }
        }
    }

    // =====================================================================
    // 3. 讀取
    // =====================================================================

    public double get(int row, int col) {
        checkIndex(row, col);
        return data[row * numCols + col];
    }

    /** 以列為主的線性索引讀取 */
    public double get(int index) {
        return data[index];
    }

    public int numRows() {
        return numRows;
    }

    public int numCols() {
        return numCols;
    }

    // =====================================================================
    // 4. 寫入
    // =====================================================================

    public void set(int row, int col, double value) {
        checkIndex(row, col);
        data[row * numCols + col] = value;
    }

    /** 以列為主的線性索引寫入（EJML 的 set(index, value)） */
    public void set(int index, double value) {
        data[index] = value;
    }

    /** 從 (row, startCol) 開始往右依序填入 values */
    public void setRow(int row, int startCol, double... values) {
        for (int i = 0; i < values.length; i++) {
            set(row, startCol + i, values[i]);
        }
    }

    /** 從 (startRow, col) 開始往下依序填入 values */
    public void setColumn(int col, int startRow, double... values) {
        for (int i = 0; i < values.length; i++) {
            set(startRow + i, col, values[i]);
        }
    }

    // =====================================================================
    // 5. 矩陣運算
    // =====================================================================

    /** 矩陣乘法：this * other */
    public SimpleMatrix mult(SimpleMatrix other) {
        if (numCols != other.numRows) {
            throw new IllegalArgumentException("矩陣乘法大小不符："
                    + numRows + "x" + numCols + " * " + other.numRows + "x" + other.numCols);
        }
        SimpleMatrix result = new SimpleMatrix(numRows, other.numCols);
        for (int r = 0; r < numRows; r++) {
            for (int c = 0; c < other.numCols; c++) {
                double sum = 0;
                for (int k = 0; k < numCols; k++) {
                    sum += get(r, k) * other.get(k, c);
                }
                result.set(r, c, sum);
            }
        }
        return result;
    }

    /** 每個元素乘上 factor，回傳新矩陣 */
    public SimpleMatrix scale(double factor) {
        SimpleMatrix result = new SimpleMatrix(numRows, numCols);
        for (int i = 0; i < data.length; i++) {
            result.data[i] = data[i] * factor;
        }
        return result;
    }

    /** 轉置矩陣 */
    public SimpleMatrix transpose() {
        SimpleMatrix result = new SimpleMatrix(numCols, numRows);
        for (int r = 0; r < numRows; r++) {
            for (int c = 0; c < numCols; c++) {
                result.set(c, r, get(r, c));
            }
        }
        return result;
    }

    /** 反矩陣（方陣），使用高斯-喬丹消去法 */
    public SimpleMatrix invert() {
        if (numRows != numCols) {
            throw new IllegalArgumentException("只有方陣可以求反矩陣");
        }
        return gaussJordanInverse(this);
    }

    /**
     * Moore-Penrose 偽反矩陣
     * 列數 >= 行數（Kinematics 的情況）：(AᵀA)⁻¹Aᵀ
     * 列數 <  行數：Aᵀ(AAᵀ)⁻¹
     */
    public SimpleMatrix pseudoInverse() {
        SimpleMatrix at = transpose();
        if (numRows >= numCols) {
            return at.mult(this).invert().mult(at);
        } else {
            return at.mult(this.mult(at).invert());
        }
    }

    // =====================================================================
    // 6. 內部計算
    // =====================================================================

    /** 高斯-喬丹消去法求反矩陣（含部分選主元，提高數值穩定度） */
    private static SimpleMatrix gaussJordanInverse(SimpleMatrix m) {
        int n = m.numRows;

        // 6-1 建立增廣矩陣 [A | I]
        double[][] aug = new double[n][2 * n];
        for (int r = 0; r < n; r++) {
            for (int c = 0; c < n; c++) {
                aug[r][c] = m.get(r, c);
            }
            aug[r][n + r] = 1.0;
        }

        for (int col = 0; col < n; col++) {
            // 6-2 找絕對值最大的主元並換列
            int pivot = col;
            for (int r = col + 1; r < n; r++) {
                if (Math.abs(aug[r][col]) > Math.abs(aug[pivot][col])) {
                    pivot = r;
                }
            }
            if (Math.abs(aug[pivot][col]) < 1e-12) {
                throw new ArithmeticException("矩陣為奇異矩陣，無法求反矩陣");
            }
            double[] tmp = aug[col];
            aug[col] = aug[pivot];
            aug[pivot] = tmp;

            // 6-3 主元列正規化
            double p = aug[col][col];
            for (int c = 0; c < 2 * n; c++) {
                aug[col][c] /= p;
            }

            // 6-4 消去其他列
            for (int r = 0; r < n; r++) {
                if (r == col) continue;
                double factor = aug[r][col];
                if (factor == 0) continue;
                for (int c = 0; c < 2 * n; c++) {
                    aug[r][c] -= factor * aug[col][c];
                }
            }
        }

        // 6-5 取出右半邊即為反矩陣
        SimpleMatrix result = new SimpleMatrix(n, n);
        for (int r = 0; r < n; r++) {
            for (int c = 0; c < n; c++) {
                result.set(r, c, aug[r][n + c]);
            }
        }
        return result;
    }

    // =====================================================================
    // 7. 工具方法
    // =====================================================================

    private void checkIndex(int row, int col) {
        if (row < 0 || row >= numRows || col < 0 || col >= numCols) {
            throw new IndexOutOfBoundsException("索引 (" + row + ", " + col + ") 超出 "
                    + numRows + "x" + numCols + " 矩陣範圍");
        }
    }
}
