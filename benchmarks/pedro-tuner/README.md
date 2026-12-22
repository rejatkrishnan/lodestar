# Pedro Pathing's tuning procedure

`ForesightTuner.java` is Pedro Pathing's own tuner, copied from their
[Quickstart](https://github.com/Pedro-Pathing/Quickstart) so that the benchmark tunes Pedro Pathing the way its
authors intend. Its license is in `LICENSE.txt`.

Two things were changed so that it runs on simulated time: `Thread.sleep` became `SimTime.sleep`, and
`System.nanoTime` became `SimTime.nanoTime`. The other files in this folder are small stand-ins for the FTC
classes it needs. They are not Pedro Pathing's code.
