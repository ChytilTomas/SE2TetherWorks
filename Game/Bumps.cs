using Keen.VRage.Library.Mathematics;
using SE2TetherWorks.Solver;

namespace SE2TetherWorks.Game;

/// <summary>
/// Only for drawing. Near the camera the graphics card pushes the drawn ground in and out by up to 0.2 m, on cliffs 0.4 m (the terrain shader's domain stage,
/// 4.1.1.97), after a texture that only the card has. Nothing collides with those bumps: not a cable, not a block, not a foot. A thin cable that lies exactly
/// on the real ground would so be drawn inside them. It is therefore drawn nearer to the camera by as much as the bumps may cover it, on the same line of
/// sight and as much thinner: on the screen it stays in its place. Nothing here goes back into the simulation.
/// </summary>
internal static class Bumps
{
    /// <param name="Out">Out of the ground, length 1.</param>
    /// <param name="Share">1 where it touches, less over the next metres, 0 away from the ground.</param>
    /// <param name="Steep">0 on level ground and without gravity, 1 on a wall.</param>
    public readonly record struct Place(Vector3D Out, double Share, double Steep);
    /// <param name="Level">How far the drawn ground may stand out of the real one, m, where it is level, and on a wall.</param>
    /// <param name="Begin">From this distance on the bumps become lower, and at the end there are none.</param>
    public readonly record struct Heights(double Level, double Wall, double Begin, double End);

    private const int Fades = 3;            // nodes from the last one that touches to the first one that is drawn where it is
    private const double Flattest = 1 / 3.0; // seen flatter than about 20 degrees the bumps in front do hide a cable, as they would a real one

    /// <summary>One for every node; empty when the cable touches no ground. Pieces that also touch something else stay where they are: a block may really be in front of them.</summary>
    public static Place[] Of(Tether? t)
    {
        if (t is not { Chain: { } chain, Rub: { } rub })
            return [];
        Place[]? all = null;
        foreach (ref readonly var c in rub.Contacts)
            if (c.Hull.Ground && c.Piece < chain.Pieces)
            {
                all ??= new Place[chain.Pieces + 1];
                for (int i = c.Piece; i <= c.Piece + 1; i++)
                    all[i] = new(all[i].Out + c.Normal, 1, 0);
            }
        if (all == null)
            return [];
        var gravity = t.GravityA + t.GravityB;
        for (int i = 0; i < all.Length; i++)
            if (all[i].Share > 0)
            {
                var way = all[i].Out.Length() > 1e-3 ? Vector3D.Normalize(all[i].Out) : default;
                all[i] = way == default ? default : new(way, 1, gravity.Length() > 1e-3 ? 1 - Math.Abs(Vector3D.Dot(way, Vector3D.Normalize(gravity))) : 0);
            }
        const double less = 1.0 / Fades;
        for (int i = 1; i < all.Length; i++)
            if (all[i].Share < all[i - 1].Share - less)
                all[i] = all[i - 1] with { Share = all[i - 1].Share - less };
        for (int i = all.Length - 2; i >= 0; i--)
            if (all[i].Share < all[i + 1].Share - less)
                all[i] = all[i + 1] with { Share = all[i + 1].Share - less };
        foreach (ref readonly var c in rub.Contacts)
            if (!c.Hull.Ground && c.Piece < chain.Pieces)
                all[c.Piece] = all[c.Piece + 1] = default;
        return all;
    }

    /// <summary>What part of the way to the eye this place is drawn nearer, 0..0.5.</summary>
    public static double Nearer(Vector3D at, Place place, Vector3D eye, Heights heights)
    {
        if (!(place.Share > 0))
            return 0;
        var sight = eye - at;
        double far = sight.Length(), left = Math.Clamp((heights.End - far) / Math.Max(1e-3, heights.End - heights.Begin), 0, 1);
        double high = (heights.Level + (heights.Wall - heights.Level) * place.Steep) * place.Share * left * left;
        if (!(high > 0) || far < 1e-3)
            return 0;
        double facing = Vector3D.Dot(place.Out, sight) / far;       // 1: seen from straight above it
        return Math.Min(0.5, high / Math.Max(facing, Flattest) * Math.Clamp(facing * 10, 0, 1) / far);
    }
}
