import java.util.Map;
import java.util.TreeMap;
import org.junit.runner.JUnitCore;
import org.junit.runner.Request;
import org.junit.runner.Result;
import org.junit.runner.notification.Failure;

/** Runs single tests many times and counts what goes wrong: Hammer <times> <class> <test>... */
public class Hammer {
    public static void main(String[] args) throws Exception {
        int times = Integer.parseInt(args[0]), bad = 0;
        Map<String, Integer> what = new TreeMap<>();
        Class<?> its = Class.forName(args[1]);
        for (int i = 0; i < times; i++) {
            for (int k = 2; k < args.length; k++) {
                Result result = new JUnitCore().run(Request.method(its, args[k]));
                if (!result.wasSuccessful()) bad++;
                for (Failure each : result.getFailures()) what.merge(each.getTestHeader() + ": " + each.getException(), 1, Integer::sum);
            }
        }
        System.out.println("RUNS " + times + " of " + (args.length - 2) + " tests, " + bad + " failed");
        what.forEach((says, n) -> System.out.println("  " + n + " x " + says));
        System.exit(0);
    }
}
