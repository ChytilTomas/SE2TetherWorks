using System.Buffers;
using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// Cables that push the bodies they touch, solved together with all these bodies in one go.
///
/// Each cable says exactly what it does to every body it is tied to for any speeds of them (<see cref="Chain.OpenPorts"/>). So only the speeds of the bodies are left to find: six numbers each. They are looked
/// for as z, the change of the speeds times the root of mass and inertia: (1 + Lt S L) z = what is missing. That is symmetric, and none of its own values is below one, whatever a body weighs; nothing is
/// divided by a mass, and what cannot move has no part in it. In turns, one cable after the other, sixteen cables on a loose plate of 30 kg would take thousands of rounds.
/// </summary>
internal static class Agreement
{
    /// <summary>So many bodies at once; the work grows with the third power. More of them take turns, cable by cable.</summary>
    internal const int Most = 32;

    /// <summary>Returns by how much the largest impulse changed. "size": the largest one.</summary>
    internal static double Find(IReadOnlyList<Tether> cables, int first, int count, Span<BodyState> bodies, out double size, Joints? joints = null)
    {
        size = 0;
        double change = 0;
        Span<int> of = stackalloc int[Most];
        int all = 0;
        for (int i = first; i < first + count; i++)
        {
            if (!Takes(cables[i], out var chain)) continue;
            chain.OpenPorts(cables[i], bodies);
            for (int p = 0; p < chain.PortCount; p++) if (bodies[chain.PortBody(p)].InvMass > 0 && Place(of[..all], chain.PortBody(p)) < 0) of[all++] = chain.PortBody(p);
        }
        for (bool more = joints != null; more; )      // what hangs on them by joints, and on that
        {
            more = false;
            foreach (var j in joints!.All)
                for (int side = 0; side < 2; side++)
                {
                    var (here, there) = side == 0 ? (j.A, j.B) : (j.B, j.A);
                    if (Place(of[..all], here) < 0 || bodies[there].InvMass <= 0 || Place(of[..all], there) >= 0 || all == Most) continue;
                    of[all++] = there; more = true;
                }
        }
        int m = 6 * all, held = 0;
        var rows = ArrayPool<double>.Shared.Rent(Math.Max(1, (joints?.All.Count ?? 0) * Joints.Rows * (m + 2)));      // each: its way in z, its length, how stiff
        Span<int> which = stackalloc int[Math.Max(1, (joints?.All.Count ?? 0) * Joints.Rows)];
        var a = ArrayPool<double>.Shared.Rent(Math.Max(1, m * m));
        Span<double> z = stackalloc double[m];
        Array.Clear(a, 0, m * m);
        for (int i = 0; i < m; i++) a[i * m + i] = 1;
        for (int i = first; i < first + count; i++)
        {
            if (!Takes(cables[i], out var chain)) continue;
            int ports = chain.PortCount;
            for (int p = 0; p < ports; p++)
            {
                int row = Place(of[..all], chain.PortBody(p));
                if (row < 0) continue;
                chain.PortWay(p, bodies[of[row]], out double l1, out var a1);
                for (int q = 0; q < ports; q++)
                {
                    int column = Place(of[..all], chain.PortBody(q));
                    if (column < 0 || column > row) continue;
                    chain.PortWay(q, bodies[of[column]], out double l2, out var a2);
                    var s = chain.PortStiff(p, q);
                    var turned = s * a2;
                    Add(a, m, 6 * row, 6 * column, s * (l1 * l2));
                    Add(a, m, 6 * row, 6 * column + 3, turned * l1);
                    Add(a, m, 6 * row + 3, 6 * column, Matrix3.TurnedTimes(a1, s) * l2);
                    Add(a, m, 6 * row + 3, 6 * column + 3, Matrix3.TurnedTimes(a1, turned));
                }
            }
        }
        if (joints != null)
        {
            double most = 1;
            for (int i = 0; i < m; i++) most = Math.Max(most, a[i * m + i]);
            double stiff = 1e4 * most;
            for (int j = 0; j < joints.All.Count; j++)
            {
                int first1 = Place(of[..all], joints.All[j].A), second = Place(of[..all], joints.All[j].B);
                if (first1 < 0 && second < 0 || first1 < 0 && bodies[joints.All[j].A].InvMass > 0 || second < 0 && bodies[joints.All[j].B].InvMass > 0) continue;
                for (int k = 0; k < Joints.Rows; k++)
                {
                    var c = rows.AsSpan(held * (m + 2), m + 2);
                    c.Clear();
                    if (first1 >= 0) joints.Way(bodies[joints.All[j].A], j, k, false, c.Slice(6 * first1, 6));
                    if (second >= 0) joints.Way(bodies[joints.All[j].B], j, k, true, c.Slice(6 * second, 6));
                    double length = 0;
                    for (int i = 0; i < m; i++) length += c[i] * c[i];
                    if (length < 1e-24) continue;       // nothing there can give way like that
                    length = Math.Sqrt(length);
                    for (int i = 0; i < m; i++) c[i] /= length;
                    (c[m], c[m + 1]) = (length, stiff);
                    if (k != Joints.Motor || joints.All[j].Most <= 0) Hold(a, m, c);
                    which[held++] = j * Joints.Rows + k;
                }
            }
        }
        // A motor holds its speed like the rest of its joint, or gives its most. Which of the two, only the solution tells: so it is solved again where that was wrong.
        int motors = 0;
        for (int h = 0; h < held; h++) if (Motor(joints, which[h]) >= 0) motors++;
        var plain = motors > 0 ? ArrayPool<double>.Shared.Rent(m * m) : a;
        if (motors > 0) a.AsSpan(0, m * m).CopyTo(plain);
        Root(a, m, rows, which[..held], joints);
        Span<BodyState> now = stackalloc BodyState[all];
        Span<double> kept = stackalloc double[m], lacking = stackalloc double[motors > 0 ? m : 0];
        // The second time only what rounding left: on a body of a few kilograms the last digit of its speed is a tenth of a newton second.
        for (int time = 0; time < 2; time++)
        {
            z.Clear();
            for (int i = first; i < first + count; i++)
            {
                if (!Takes(cables[i], out var chain)) continue;
                chain.AskPorts(cables[i], bodies);
                for (int p = 0; p < chain.PortCount; p++)
                {
                    int row = Place(of[..all], chain.PortBody(p));
                    if (row < 0) continue;
                    chain.PortWay(p, bodies[of[row]], out double l, out var w);
                    Vector3D lacks = chain.PortLacks(p), turn = Matrix3.TurnedTimes(w, lacks);
                    z[6 * row] += lacks.X * l; z[6 * row + 1] += lacks.Y * l; z[6 * row + 2] += lacks.Z * l;
                    z[6 * row + 3] += turn.X; z[6 * row + 4] += turn.Y; z[6 * row + 5] += turn.Z;
                }
            }
            if (motors > 0) z.CopyTo(lacking);
            for (int turn = 0; ; turn++)
            {
                for (int h = 0; h < held; h++)
                {
                    var c = rows.AsSpan(h * (m + 2), m + 2);
                    int j = Motor(joints, which[h]);
                    if (j >= 0 && joints!.Full[j] != 0) { double more = (joints.Full[j] * joints.Limit(j) - joints.Gave[j]) * c[m]; for (int i = 0; i < m; i++) z[i] += c[i] * more; continue; }
                    double off = joints!.Off(bodies, which[h] / Joints.Rows, which[h] % Joints.Rows) / c[m];
                    for (int i = 0; i < m; i++) z[i] -= c[i] * c[m + 1] * off;
                }
                for (int r = 0; r < m; r++) { double x = z[r]; for (int k = 0; k < r; k++) x -= a[r * m + k] * z[k]; z[r] = x * a[r * m + r]; }
                for (int r = m - 1; r >= 0; r--) { double x = z[r]; for (int k = r + 1; k < m; k++) x -= a[k * m + r] * z[k]; z[r] = x * a[r * m + r]; }
                if (motors == 0 || time > 0 || turn == 6) break;
                bool other = false;
                for (int h = 0; h < held; h++)
                {
                    int j = Motor(joints, which[h]);
                    if (j < 0) continue;
                    var c = rows.AsSpan(h * (m + 2), m + 2);
                    double off = Left(joints!, bodies, which[h], c, z);
                    int full = joints!.Full[j];
                    if (full == 0) { double gives = joints.Gave[j] - c[m + 1] * off / c[m]; if (Math.Abs(gives) > joints.Limit(j) * (1 + 1e-9)) { joints.Full[j] = Math.Sign(gives); other = true; } }
                    else if (off * full > 1e-9) { joints.Full[j] = 0; other = true; }        // faster than it wants to be
                }
                if (!other) break;
                plain.AsSpan(0, m * m).CopyTo(a);
                Root(a, m, rows, which[..held], joints);
                lacking.CopyTo(z);
            }
            // what the joints add, from the speeds before this step and what it changes
            kept.Clear();
            for (int h = 0; h < held; h++)
            {
                var c = rows.AsSpan(h * (m + 2), m + 2);
                int j = Motor(joints, which[h]);
                double gives = j >= 0 && joints!.Full[j] != 0 ? (joints.Full[j] * joints.Limit(j) - joints.Gave[j]) * c[m] : -c[m + 1] * Left(joints!, bodies, which[h], c, z);
                if (j >= 0) joints!.Gave[j] += gives / c[m];
                for (int i = 0; i < m; i++) kept[i] += c[i] * gives;
            }
            for (int b = 0; b < all; b++)
            {
                ref var body = ref bodies[of[b]];
                now[b] = body;
                body.V += new Vector3D(z[6 * b], z[6 * b + 1], z[6 * b + 2]) * Math.Sqrt(body.InvMass);
                body.W += body.I1 * z[6 * b + 3] + body.I2 * z[6 * b + 4] + body.I3 * z[6 * b + 5];
            }
            for (int i = first; i < first + count; i++) if (Takes(cables[i], out var chain)) chain.AskPorts(cables[i], bodies);
            // The bodies get what the cables give at these speeds, not the speeds: so nothing is made or lost, to the last digit.
            for (int b = 0; b < all; b++) (bodies[of[b]].V, bodies[of[b]].W) = (now[b].V, now[b].W);
            if (held > 0)
                for (int b = 0; b < all; b++)
                {
                    ref var body = ref bodies[of[b]];
                    body.V += new Vector3D(kept[6 * b], kept[6 * b + 1], kept[6 * b + 2]) * Math.Sqrt(body.InvMass);
                    body.W += body.I1 * kept[6 * b + 3] + body.I2 * kept[6 * b + 4] + body.I3 * kept[6 * b + 5];
                }
            for (int i = first; i < first + count; i++)
                if (Takes(cables[i], out var chain))
                {
                    double more = chain.GivePorts(cables[i], bodies, out double most);
                    if (time == 0) change = Math.Max(change, more);
                    size = Math.Max(size, most);
                }
        }
        if (motors > 0) ArrayPool<double>.Shared.Return(plain);
        ArrayPool<double>.Shared.Return(a);
        ArrayPool<double>.Shared.Return(rows);
        return change;
    }

    /// <summary>The joint whose motor this row is, or -1.</summary>
    private static int Motor(Joints? joints, int row) => row % Joints.Rows == Joints.Motor && joints!.All[row / Joints.Rows].Most > 0 ? row / Joints.Rows : -1;
    private static void Hold(double[] a, int m, ReadOnlySpan<double> c)
    {
        for (int r = 0; r < m; r++) if (c[r] != 0) for (int q = 0; q <= r; q++) a[r * m + q] += c[m + 1] * c[r] * c[q];
    }
    /// <summary>How far the row will be from where it should be, with these changes of the speeds.</summary>
    private static double Left(Joints joints, ReadOnlySpan<BodyState> bodies, int row, ReadOnlySpan<double> c, ReadOnlySpan<double> z)
    {
        double off = joints.Off(bodies, row / Joints.Rows, row % Joints.Rows) / c[z.Length];
        for (int i = 0; i < z.Length; i++) off += c[i] * z[i];
        return off;
    }
    /// <summary>The triangular root, with the motors that hold their speed.</summary>
    private static void Root(double[] a, int m, double[] rows, ReadOnlySpan<int> which, Joints? joints)
    {
        for (int h = 0; h < which.Length; h++)
            if (Motor(joints, which[h]) is >= 0 and var j && joints!.Full[j] == 0) Hold(a, m, rows.AsSpan(h * (m + 2), m + 2));
        for (int r = 0; r < m; r++)
            for (int q = 0; q <= r; q++)
            {
                double both = a[r * m + q];
                for (int k = 0; k < q; k++) both -= a[r * m + k] * a[q * m + k];
                a[r * m + q] = q == r ? 1 / Math.Sqrt(both) : both * a[q * m + q];
            }
    }

    private static bool Takes(Tether t, out Chain chain) { chain = t.Chain!; return t.Softness > 0 && t.Chain != null; }

    /// <summary>Few enough bodies for all of these cables at once?</summary>
    internal static bool Fits(IReadOnlyList<Tether> cables, ReadOnlySpan<BodyState> bodies)
    {
        Span<int> of = stackalloc int[Most];
        int all = 0;
        bool fits = true;
        foreach (var t in cables)
        {
            if (!Takes(t, out var chain)) continue;
            Count(bodies, of, t.BodyA);
            if (t.Touch == null) Count(bodies, of, t.BodyB);
            else for (int i = 0; i < t.Touch.Count; i++) Count(bodies, of, t.Touch.Contacts[i].Body);
            if (t.Rub is { } rub) for (int k = 0; k < rub.Slots; k++) Count(bodies, of, rub.SlotBody(k));
        }
        return fits;
        void Count(ReadOnlySpan<BodyState> from, Span<int> known, int body)
        {
            if (!fits || from[body].InvMass <= 0 || Place(known[..all], body) >= 0) return;
            if (all == Most) fits = false; else known[all++] = body;
        }
    }

    private static int Place(ReadOnlySpan<int> of, int body) => of.IndexOf(body);

    private static void Add(double[] a, int m, int row, int column, in Matrix3 b)
    {
        int r = row * m + column;
        a[r] += b.Xx; a[r + 1] += b.Xy; a[r + 2] += b.Xz; r += m;
        a[r] += b.Yx; a[r + 1] += b.Yy; a[r + 2] += b.Yz; r += m;
        a[r] += b.Zx; a[r + 1] += b.Zy; a[r + 2] += b.Zz;
    }
}
