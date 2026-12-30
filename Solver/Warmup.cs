using Keen.VRage.Library.Mathematics;

namespace SE2TetherWorks.Solver;

/// <summary>
/// Solves a few seconds of made-up cables, so that .NET has translated all of the solver before the first real cable: that took 17 ms of its first tick.
/// Touches nothing but its own bodies and can run on any thread; the solver keeps nothing between two ticks except in the cables themselves, so no result
/// of a real cable depends on whether this ran.
/// </summary>
internal static class Warmup
{
    public static void Run()
    {
        const double h = 1.0 / 60;
        var fall = new Vector3D(0, -10, 0);
        // values of its own: what the player has set must not decide which paths are run
        var set = new TetherSettings { MassPerMetreKg = 3, MaxTensionN = 1e7, Winch = new() { BrakeHoldN = 3e4, PullN = 2.5e4 } };
        BodyState Body(Vector3D at, double mass) => new() { Com = at, InvMass = mass > 0 ? 1 / mass : 0, I1 = Axis(1, 0, 0, mass), I2 = Axis(0, 1, 0, mass), I3 = Axis(0, 0, 1, mass) };
        static Vector3D Axis(double x, double y, double z, double mass) => mass > 0 ? new Vector3D(x, y, z) * Math.Sqrt(1 / mass) : default;

        foreach (double perMetre in new[] { 3.0, 0 })       // flexible, and straight without mass
        {
            var s = set with { MassPerMetreKg = perMetre };
            BodyState[] bodies = [Body(default, 0), Body(new(3, -12, 0), 1000), Body(new(8, -14, 0), 1000)];
            List<Tether> cables = [new(1, 10), new(2, 6)];
            for (int i = 0; i < 90; i++)
            {
                (cables[0].BodyA, cables[0].BodyB, cables[0].PointA, cables[0].PointB) = (0, 1, default, bodies[1].Com + new Vector3D(0, 1, 0));
                (cables[1].BodyA, cables[1].BodyB, cables[1].PointA, cables[1].PointB) = (1, 2, bodies[1].Com, bodies[2].Com);
                foreach (var t in cables) { t.GravityA = t.GravityB = fall; t.Drive(i < 45 ? 1 : -1, h, s); }
                Fall(bodies, 1);
                TetherSolver.Solve(bodies, cables, h, i == 80 ? s with { MaxTensionN = 1 } : s, 300);
                Move(bodies);
            }
        }
        {   // a winch: lowers, lifts, is too weak, slips, runs out of electricity
            BodyState[] bodies = [Body(default, 0), Body(new(0, -6, 0), 1000)];
            var winch = Winch.Fixed(1, set.Winch, 5.5);
            for (int i = 0; i < 240; i++)
            {
                if (i == 150) bodies[1].InvMass = 1.0 / 4000;
                Step(winch, bodies, i < 60 ? 1 : i < 180 ? -1 : 0, i < 170 ? 1e6 : 0);
            }
        }
        {   // and one with its head: out, and in again
            BodyState[] bodies = [Body(default, 0), default];
            var winch = Winch.Docked(1, set.Winch);
            for (int i = 0; i < 300; i++) Step(winch, bodies, i < 90 ? 1 : -1, 1e6);
        }

        {   // a head that is pulled to a loose slab, rubs on it, and then holds it
            BodyState[] bodies = [Body(default, 0), Body(new(0.3, -6.5, 0), 500), default];
            var winch = Winch.Docked(1, set.Winch);
            var touch = new HeadTouch();
            for (int i = 0; i < 300; i++)
            {
                winch.Ask(i < 90 ? 1 : i < 220 ? 0 : -1);
                if (i == 100) winch.Control.Attraction = true;
                if (i == 280) winch.Control.Unlock();
                winch.Before(h, set, 1e6, true, 0);
                if (winch.Cable is { } t && winch.Head is { } head)
                {
                    (t.BodyA, t.BodyB, t.PointA, t.GravityA, t.GravityB) = (0, 2, default, fall, fall);
                    var top = new Vector3D(head.X.X, bodies[1].Com.Y + 0.5, head.X.Z);
                    if (i == 200) winch.Lock();
                    if (winch.HeadState == HeadState.Locked)
                    {
                        (t.BodyB, t.PointB, t.Touch) = (1, head.X, null);
                        head.Ride(ref bodies[1], head.X, fall, h);
                    }
                    else
                    {
                        bodies[2] = head.Body(fall, h);
                        (t.PointB, t.Touch) = (head.X, touch);
                        touch.Clear();
                        touch.Contacts[touch.Count++] = new Contact { Body = 1, Point = top, Normal = new(0, 1, 0), Gap = head.X.Y - top.Y - 0.2, Falls = fall * h };
                        if (winch.MagnetPulls) (touch.Pull, touch.PulledPoint, touch.PulledBody) = (new(0, -40, 0), top, 1);
                    }
                    head.Face(new(0.1, -1, 0), 0.05);
                    TetherSolver.Solve(bodies, [t], h, set, 300);
                    if (winch.HeadState == HeadState.Locked) head.Rode(bodies[1], h); else head.Take(bodies[2], h);
                }
                winch.After(h, set, default, default, new(0, -1, 0));
                bodies[1].Com += bodies[1].V * h;
                if (i > 200) bodies[1].V += fall * h;
            }
        }

        {   // a flexible cable that breaks, and its parts; the winch then gets a new one
            BodyState[] bodies = [Body(default, 0), Body(new(0, -6, 0), 1000), default, default];
            var weak = set with { MaxTensionN = 5e3 };
            var winch = Winch.Fixed(1, set.Winch, 6);
            Stump? left = null;
            for (int i = 0; i < 60; i++)
            {
                winch.Before(h, weak, 0, false, 0);
                Fall(bodies, 1);
                var end = bodies[1].Com;
                List<Tether> solving = [];
                if (winch.Cable is { } t) { (t.BodyA, t.BodyB, t.PointA, t.PointB, t.GravityA, t.GravityB, t.Own) = (0, 1, default, end, fall, fall, weak); solving.Add(t); }
                if (left != null)
                {
                    int next = 2;
                    left.Before(b => { bodies[next] = b; return next++; }, h);
                    if (left.Near is { } near) { (near.BodyA, near.PointA) = (0, default); solving.Add(near); }
                    if (left.Far?.Cable is { } far) { (far.BodyB, far.PointB) = (1, end); solving.Add(far); }
                }
                if (solving.Count > 0) TetherSolver.Solve(bodies, solving, h, weak, 300);
                left?.After(bodies, h);
                if (winch.Cable is { BrokeAt: > 0 }) left = winch.Break(h, weak);
                winch.After(h, weak, default, default, new(0, -1, 0));
                Move(bodies);
            }
            winch.FitCable();
        }

        {   // a cable that falls on uneven ground and over a block
            var land = new Hull.Land();
            Vector3D At(int x, int z) => new(x, .2 * Math.Sin(x * 1.7) * Math.Cos(z * 2.3), z);
            for (int x = -6; x < 6; x++) for (int z = -3; z < 3; z++) { land.Add(At(x, z), At(x, z + 1), At(x + 1, z)); land.Add(At(x + 1, z), At(x, z + 1), At(x + 1, z + 1)); }
            var ground = new Few();
            for (int i = 0; i < land.Count; i++) if (land.Make(i) is { } hull) ground.All.Add(hull);
            var corners = new Vector3D[8];
            for (int i = 0; i < 8; i++) corners[i] = new((i & 1) - .5, (i >> 1 & 1) * 1.5 - .5, (i >> 2) - .5);
            var block = new Few();
            if (Hull.Sharp(corners, [(0, 2, 1), (1, 2, 3), (4, 5, 6), (5, 7, 6), (0, 1, 4), (1, 5, 4), (2, 6, 3), (3, 6, 7), (0, 4, 2), (2, 4, 6), (1, 3, 5), (3, 7, 5)], 0) is { } box) block.All.Add(box);
            BodyState[] bodies = [Body(default, 0)];
            Vector3D a = new(-5, 2, .2), b = new(5, 2, -.2);
            var t = new Tether(1, 12) { PointA = a, PointB = b, GravityA = fall, GravityB = fall, Rub = new CableTouch { Radius = .02, Friction = .2 } };
            foreach (var shapes in new[] { ground, block }) t.Rub.Obstacles.Add(new() { Body = 0, Shapes = shapes, X = new(1, 0, 0), Y = new(0, 1, 0), Z = new(0, 0, 1) });
            for (int i = 0; i < 150; i++) TetherSolver.Solve(bodies, [t], h, set, 300);
        }

        void Step(Winch winch, BodyState[] bodies, int way, double paid)
        {
            winch.Ask(way);
            winch.Before(h, set, paid, paid > 0, 0);
            Fall(bodies, winch.HeadState == HeadState.Fixed ? 1 : 2);
            if (winch.Cable is { } t)
            {
                if (winch.Head is { } head) bodies[1] = head.Body(fall, h);
                (t.BodyA, t.BodyB, t.PointA, t.PointB, t.GravityA, t.GravityB) = (0, 1, default, bodies[1].Com, fall, fall);
                TetherSolver.Solve(bodies, [t], h, set, 300);
                winch.Head?.Take(bodies[1], h);
            }
            winch.After(h, set, default, default, new(0, -1, 0));
            Move(bodies);
        }
        void Fall(BodyState[] bodies, int from) { for (int i = from; i < bodies.Length; i++) bodies[i].V += fall * h; }
        static void Move(BodyState[] bodies) { for (int i = 0; i < bodies.Length; i++) bodies[i].Com += bodies[i].V * h; }
    }

    private sealed class Few : IShapes
    {
        public readonly List<Hull> All = [];
        public int Version => 0;
        public bool Near(in Vector3D min, in Vector3D max, List<Hull> into)
        {
            foreach (var hull in All)
                if (hull.Min.X <= max.X && hull.Min.Y <= max.Y && hull.Min.Z <= max.Z && hull.Max.X >= min.X && hull.Max.Y >= min.Y && hull.Max.Z >= min.Z) into.Add(hull);
            return false;
        }
    }
}
