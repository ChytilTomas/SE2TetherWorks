namespace SE2TetherWorks.Looks;

/// <summary>
/// An even clock for the drawing. The server's ticks and the pictures of the screen each go at their own pace: a picture finds no new tick, one, or two, and what is drawn as the newest tick has it stands still
/// and then jumps twice as far. This clock goes on evenly, a tick and a half behind the newest, so there is nearly always a tick on either side of it. No game types: tests/LooksCheck runs it.
/// </summary>
internal sealed class SmoothClock
{
    private const double Behind = 1.5, Follow = .03, Still = 6;      // ticks; so much of what it is off is made good with each picture; ticks without a new one
    private double _clock, _newest = double.NaN, _since, _frame, _rate = 1;

    /// <param name="newest">The time of the newest tick, s.</param>
    /// <param name="gap">From one tick to the next, s.</param>
    /// <param name="passed">Since the picture before, by a real clock, s.</param>
    /// <returns>The time to draw, on the server's clock.</returns>
    public double Next(double newest, double gap, double passed)
    {
        passed = Math.Clamp(passed, 1e-4, .25);
        double came = newest - _newest;
        if (!(came >= 0 && came < 30 * gap) || came > 0 && _since >= Still * gap)       // the first one, another world, or on after a pause
            (_clock, _newest, _since, _frame, _rate, came) = (newest, newest, 0, passed, 1, passed);
        _newest = newest;
        _frame += (passed - _frame) * .1;
        double step = passed > 2 * _frame + .004 ? passed : _frame;        // a picture that took much longer did so on the screen too
        _rate = Math.Clamp(_rate + (came / step - _rate) * Follow, 0, 2);               // below 1 when the simulation is slower than it should be, 0 in a pause
        _since = came > 0 ? 0 : _since + step;
        _clock += step * _rate;
        double off = newest + Math.Min(_since * _rate, 2 * gap) - _clock;
        _clock += Math.Abs(off) > 5 * gap ? off : off * Follow;
        return _clock - Behind * gap;
    }
}
