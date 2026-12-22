package io.github.rejatkrishnan.lodestar.dashboard;

import java.lang.annotation.Documented;
import java.lang.annotation.ElementType;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;
import java.lang.annotation.Target;

/**
 * Makes a number in your code changeable from the dashboard while the robot runs. It works on {@code
 * double}, {@code int} and {@code boolean} fields of your Robot class and of your OpModes.
 *
 * <pre>{@code
 * @Live(min = 0, max = 6000) public double launchRpm = 2600;
 * }</pre>
 *
 * <p>Read the field each time you use it, for example with {@code () -> launchRpm}, or the change will
 * not be noticed.
 */
@Documented
@Retention(RetentionPolicy.RUNTIME)
@Target(ElementType.FIELD)
public @interface Live {
    double min() default Double.NaN;

    double max() default Double.NaN;

    /** A few words shown under the number. */
    String note() default "";
}
