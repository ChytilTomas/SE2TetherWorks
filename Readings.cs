using System.Globalization;
using SE2Core;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks;

/// <summary>The readings of every cable as a table (tethers-*.csv next to the log), to check a test afterwards. Server thread only.</summary>
internal static class Readings
{
    private const long MostBytes = 50_000_000;
    private static StreamWriter? _file;
    private static bool _failed;
    private static readonly Tether None = new(0, 0);
    private static double _time, _next, _flush;

    public static void Tick(double h, IEnumerable<(Winch Winch, CableKind Kind, int Body)> winches, ReadOnlySpan<BodyState> bodies, SolverStats stats, double perSecond)
    {
        _time += h;
        if (_failed || perSecond <= 0 || _time < _next)
            return;
        _next = _time + 1 / perSecond - h / 2;
        try
        {
            if (_file == null)
            {
                string folder = Path.GetDirectoryName(Log.Path) ?? Path.GetTempPath();
                _file = new StreamWriter(Path.Combine(folder, $"tethers-{DateTime.Now:yyyyMMdd-HHmmss}.csv"));
                _file.WriteLine("time_s,cable,state,length_m,length_rate_m_s,distance_m,relative_speed_m_s,tension_N,peak_N,impulse_Ns,taut_impulse_Ns,tensionA_N,tensionB_N,impulseB_Ns,pieces,passes,sag_m,catches,friction_loss_J,massA_kg,vAx,vAy,vAz,spinA_rad_s,massB_kg,vBx,vBy,vBz,spinB_rad_s,cables,rounds,solver_us,winch,head,drum_m_s,power_W,electricity_J,work_J,heat_J,load,brake,brake_load,brake_slipped_m,missed_ticks,missed_worst_mm,magnet,magnet_N,surfaces_us,class,magnet_use,broken,contacts,contact_N,contact_mm,contact_loss_J,edges,edge_loss_J,looks,shapes,contact_us,around_us,bend_radius_m,overbent_m,overbent_s,overbent,jam,held_N,outlet_deg");
            }
            foreach (var (w, kind, body) in winches)
            {
                var t = w.Cable ?? None;        // the head is in its housing: no cable outside
                if (t.State == TetherState.Released || body < 0)
                    continue;
                ref readonly var a = ref bodies[body]; ref readonly var b = ref bodies[w.Cable == null ? body : t.BodyB];
                _file.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"{_time:0.000},{w.Id},{t.State},{w.Length:0.000},{t.LengthRate:0.000},{t.Distance:0.0000},{t.RelativeSpeed:0.0000},{t.Tension:0.0},{t.PeakTension:0.0},{t.ImpulseOnA.Length():0.00},{t.TautImpulse:0.0},{t.TensionA:0.0},{t.TensionB:0.0},{t.ImpulseOnB.Length():0.00},{t.Chain?.Pieces ?? 1},{t.Chain?.Passes ?? 0},{t.Chain?.Sag ?? 0:0.000},{t.Catches},{t.FrictionLoss:0.0},{Mass(a):0.0},{a.V.X:0.0000},{a.V.Y:0.0000},{a.V.Z:0.0000},{a.W.Length():0.0000},{Mass(b):0.0},{b.V.X:0.0000},{b.V.Y:0.0000},{b.V.Z:0.0000},{b.W.Length():0.0000},{stats.Tethers},{stats.Iterations},{stats.Microseconds:0.0},{w.State},{w.HeadState},{w.Rate:0.000},{w.Power:0},{w.Electricity:0},{w.Work:0},{w.Heat:0},{w.Load:0.000},{(w.Brake ? 1 : 0)},{w.BrakeLoad:0.000},{w.Slipped:0.000},{t.Misses},{t.WorstMissM * 1000:0.0000},{w.Magnet},{w.MagnetLoad:0.0},{stats.SurfaceMicroseconds:0},{kind},{w.MagnetUse:0.000},{(w.Broken ? 1 : 0)},{t.Rub?.Count ?? 0},{t.Rub?.Force ?? 0:0.0},{(t.Rub?.Depth ?? 0) * 1000:0.00},{t.Rub?.Loss ?? 0:0.0},{t.Chain?.SlideCount ?? 0},{t.Chain?.SlideLoss ?? 0:0.0},{t.Rub?.Rounds ?? 0},{t.Rub?.Pairs ?? 0},{t.Rub?.Microseconds ?? 0:0.0},{stats.AroundMicroseconds:0},{(double.IsFinite(t.Curve.RadiusM) ? t.Curve.RadiusM : 0):0.000},{t.Curve.BelowM:0.00},{t.OverbentS:0.0},{t.Overbent:0.0},{w.Jam},{w.Held:0},{w.OutletDeg:0.0}"));
            }
            if (_time >= _flush)       // the game may end without a word
            {
                _flush = _time + 1;
                _file.Flush();
            }
            if (_file.BaseStream.Position > MostBytes)
                throw new IOException("the file has reached 50 MB");
        }
        catch (Exception ex)
        {
            _failed = true;
            Log.Write($"READINGS stopped: {ex.Message}");
            Close();
        }
    }

    /// <summary>0 = static.</summary>
    private static double Mass(in BodyState b) => b.InvMass > 0 ? 1 / b.InvMass : 0;

    public static void Close()
    {
        try { _file?.Dispose(); }
        catch (Exception ex) { Log.Write($"READINGS not closed: {ex.Message}"); }
        _file = null;
    }
}
