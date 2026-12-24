# Pedro Pathing's tuning procedure

`ForesightTuner.java` is Pedro Pathing's own tuner, copied from their [Quickstart](https://github.com/Pedro-Pathing/Quickstart), so
that the race and the benchmark tune Pedro Pathing the way its authors intend. Its license is in `LICENSE.txt`.

It measures and calculates exactly as the original does. Only its package and its clock were changed: `Thread.sleep`,
`System.nanoTime` and `ElapsedTime` now go by `Time.java`, so that it also runs in a simulation. The other files in this folder are
small stand-ins for the classes that it needs, such as the web page where it asks questions. They are not Pedro Pathing's code.
