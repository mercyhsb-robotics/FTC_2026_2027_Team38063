package org.firstinspires.ftc.teamcode.subsystems;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Proxy;

/** Pretend hardware: {@code handler} sees every call; its null result becomes the default of the return type. */
final class Pretend {
    static <T> T device(Class<T> type, InvocationHandler handler, Class<?>... alsoImplements) {
        Class<?>[] types = new Class<?>[alsoImplements.length + 1];
        types[0] = type;
        System.arraycopy(alsoImplements, 0, types, 1, alsoImplements.length);
        return type.cast(Proxy.newProxyInstance(Pretend.class.getClassLoader(), types, (proxy, method, args) -> {
            Object result = handler.invoke(proxy, method, args);
            return result != null ? result : defaultFor(method.getReturnType());
        }));
    }

    private static Object defaultFor(Class<?> type) {
        if (type == boolean.class) {
            return false;
        } else if (type == double.class) {
            return 0.0;
        } else if (type == int.class) {
            return 0;
        } else if (type == long.class) {
            return 0L;
        } else if (type == float.class) {
            return 0.0f;
        }
        return null;
    }
}
