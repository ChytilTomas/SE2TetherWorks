using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// The way from one state of the search to the next as an arc. A pass takes every piece as a spring along the direction it has now, and moves its ends in straight lines. A piece that turns by more than a little
/// gets longer that way, and steel does not: of a step that would turn a piece of 4 cm by 13 cm only a fiftieth part could be gone, and all passes ran out with a pull of 14 times that of the motor
/// (cable whipped off between two edges close to each other; test DragHunt). So the ends are also moved in by what the turning makes each piece too long, which is a square of how far one goes: with the
/// equations that are there already, all pieces, bends and slides at once. The energy is looked at along that way like along a straight one, so it only ever goes down here as well.
/// </summary>
internal sealed partial class Chain
{
    /// <summary>With less than this share of a step the straight way is not good enough.</summary>
    private const double TooShort = 0.5;

    private Vector3D[] _bow = [], _bowKeep = [], _bowPush = [];      // what the whole arc is away from the straight way at its end
    private double[] _bowPull = [];
    private readonly double[] _bowSig = new double[MostSlides], _bowSigKeep = new double[MostSlides], _bowDrive = new double[MostSlides];
    private Vector3D _bowTurn;

    /// <summary>Finds the arc for the step that was just solved. The fixings, and all bodies that are touched, stay on the straight way. False: no piece turns.</summary>
    private bool Bow(Tether t, ReadOnlySpan<BodyState> bodies)
    {
        int n = Pieces, all = n + 1 + _cols;
        if (_bow.Length < all) { Array.Resize(ref _bow, _next.Length); Array.Resize(ref _bowKeep, _next.Length); Array.Resize(ref _bowPush, _next.Length); Array.Resize(ref _bowPull, _next.Length); }
        bool turns = false;
        for (int c = 0; c < _slid; c++) _bowDrive[c] = _drive[c];
        for (int i = 0; i < n; i++)
        {
            _bowPush[i] = _p[i];
            if (!_taut[i]) continue;
            var goes = (_next[i + 1] - _next[i] - _at[i + 1] + _at[i]) * _h;
            var side = goes - _n[i] * Vector3D.Dot(goes, _n[i]);
            double longer = side.LengthSquared() / (2 * Math.Max(_ends[i], 1e-3 * Rest[i]));
            if (!(longer > 1e-9)) continue;
            turns = true;
            double pull = _axial[i] * longer / _h;
            _p[i] += _n[i] * pull;
            for (int c = 0; c < _slid; c++) { if (_slot[c] == i) _drive[c] += pull; else if (_slot[c] == i + 1) _drive[c] -= pull; }
        }
        if (!turns) return false;
        Array.Copy(_next, _bowKeep, all); Array.Copy(Tension, _bowPull, n); Array.Copy(_sig, _bowSigKeep, _slid);
        var turn = _turn;
        Fill();
        Recover(t, bodies);
        for (int i = 0; i <= n; i++) _bow[i] = _next[i] - _bowKeep[i];
        for (int c = 0; c < _slid; c++) (_bowSig[c], _drive[c]) = (_sig[c] - _bowSigKeep[c], _bowDrive[c]);
        _bowTurn = _turn - turn;
        _turn = turn;
        Array.Copy(_bowKeep, _next, all); Array.Copy(_bowPull, Tension, n); Array.Copy(_bowSigKeep, _sig, _slid); Array.Copy(_bowPush, _p, n);
        return true;
    }

    /// <summary>What resists with its mass and its bends, as in <see cref="Step"/>: between the straight way and what the arc is beside it, and that alone.</summary>
    private (double Across, double Own) Resists(int n)
    {
        double across = 0, own = 0;
        for (int c = 0; c < _slid; c++)
        {
            int e = _slot[c];
            double more = _sig[c] - _sigAt[c], less = _bowSig[c];
            across += more * Vector3D.Dot(_along2[c], _bow[e]) + less * Vector3D.Dot(_along2[c], _next[e] - _at[e]) + _runsWith[c] * more * less;
            own += less * (2 * Vector3D.Dot(_along2[c], _bow[e]) + _runsWith[c] * less);
        }
        for (int i = 1; i < n; i++)
        {
            Vector3D d = _next[i] - _at[i], e = _bow[i], held = e * Mass(i) + Grip[i] * e;
            across += Vector3D.Dot(d, held); own += Vector3D.Dot(e, held);
        }
        if (!_bends) return (across, own);
        var turn = _turn - _atTurn;
        Vector3D D(int i) => _next[i] - _at[i];
        for (int i = 1; i < n; i++)
        {
            Vector3D d = (D(i + 1) - D(i)) * _after1[i] - (D(i) - D(i - 1)) * _before1[i] - turn.Cross(_curve[i]) + (_slid > 0 ? OnlyRuns(i, _sig, _sigAt) : default), e = (_bow[i + 1] - _bow[i]) * _after1[i] - (_bow[i] - _bow[i - 1]) * _before1[i] - _bowTurn.Cross(_curve[i]) + (_slid > 0 ? OnlyRuns(i, _bowSig) : default);
            across += _stiff[i] * _h * _h * Vector3D.Dot(d, e); own += _stiff[i] * _h * _h * e.LengthSquared();
        }
        for (int i = 0; i < n && _turns; i++)
        {
            Vector3D d = (D(i + 1) - D(i)) / Rest[i] - turn.Cross(_along[i]), e = (_bow[i + 1] - _bow[i]) / Rest[i] - _bowTurn.Cross(_along[i]);
            across += _hold[i] * _h * _h * Vector3D.Dot(d, e); own += _hold[i] * _h * _h * e.LengthSquared();
        }
        return (across, own);
    }
}
