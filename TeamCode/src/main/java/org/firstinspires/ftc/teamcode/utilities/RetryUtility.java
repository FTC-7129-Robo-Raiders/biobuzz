package org.firstinspires.ftc.teamcode.utilities;

import java.util.concurrent.Callable;
import java.util.function.Function;

public class RetryUtility {
    /**
     * Retry the given task until it does not raise an exception
     * @param maxAttempts The maximum number of times the task will be retried
     * @param delayMillis The delay (in milliseconds) between retries
     * @param task The task to attempt
     * @return The result of the task when it is successful
     */
    public static <T> T retry(int maxAttempts, long delayMillis, Callable<T> task) throws Exception {
        Exception lastException = null;

        for (int attempt = 1; attempt <= maxAttempts; attempt++) {
            try {
                return task.call();
            } catch (Exception e) {
                lastException = e;
                if (attempt < maxAttempts) {
                    Thread.sleep(delayMillis);
                }
            }
        }
        assert lastException != null;
        throw lastException;
    }

    /**
     * Retry the given task until it does not raise an exception
     * @param maxAttempts The maximum number of times the task will be retried
     * @param delayMillis The delay (in milliseconds) between retries
     * @param task The task to attempt
     * @param predicate A predicate function to run on the result of the task; if it returns
     *                  true, the result will be returned. Otherwise the task will potentially
     *                  be retried
     * @return The result of the task when it is successful
     */
    public static <T> T retry(int maxAttempts, long delayMillis, Callable<T> task, Function<T, Boolean> predicate) throws Exception {
        return retry(maxAttempts, delayMillis, () -> {
            T result = task.call();
            if (predicate.apply(result)) {
                return result;
            }
            throw new Exception("Retriable predicate returned false. Potentially retrying until predicate condition is met");
        });
    }
}
