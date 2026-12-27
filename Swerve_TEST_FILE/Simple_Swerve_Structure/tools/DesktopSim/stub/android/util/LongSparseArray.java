package android.util;

import java.util.HashMap;

/** 電腦模擬用的假 Android 類別：SDK 的 ThreadPool（OpMode 的執行緒）會用到 */
public class LongSparseArray<E> {
    private final HashMap<Long, E> map = new HashMap<>();

    public void put(long key, E value) {
        map.put(key, value);
    }

    public E get(long key, E ifMissing) {
        return map.getOrDefault(key, ifMissing);
    }

    public void remove(long key) {
        map.remove(key);
    }
}
