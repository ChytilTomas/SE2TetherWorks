using System.Reflection;
using System.Runtime.CompilerServices;
using HarmonyLib;
using SE2Core;

namespace SE2TetherWorks;

/// <summary>
/// Windows can refuse for a moment to let Harmony change code while the game starts (seen in 1 of 27 starts: "patching failed: Win32Exception").
/// The shared core hooks once, so the whole plugin stayed off until the next start. This tries the refused features again.
/// </summary>
internal static class HookRetry
{
    private const int Most = 10;
    private static int _tries;

    /// <summary>One try. Call it once a second on the engine thread, never from inside a hook, until it returns true.</summary>
    public static bool Step(Harmony harmony)
    {
        if (!Feature.All.Any(Refused))
            return true;
        if (_tries++ == Most)
        {
            Log.Write($"Hooking was refused {Most} more times. TetherWorks stays off until the game is started again.");
            return true;
        }
        if (Clean(harmony))
            foreach (var f in Feature.All)      // in the order of definition: what a feature needs comes before it
            {
                if (f.On || f.OffReason == null || Missing(f).Count > 0 || !Needs(f).All(n => n.On) || !(Refused(f) || f.OffReason.StartsWith("needs ")))
                    continue;
                SetOffReason(f, null);
                Apply(f);
                if (!f.On)
                    break;
                Log.Write($"Feature \"{f.Name}\": ON ({Applied(f).Count} hooks), at try {_tries + 1}");
            }
        if (Feature.All.FirstOrDefault(Refused) is { } still)
            Log.Write($"Feature \"{still.Name}\": try {_tries + 1} refused too ({still.OffReason})");
        return false;       // the next call sees whether anything is left
    }

    private static bool Refused(Feature f) => !f.On && f.OffReason is { } why && why.StartsWith("patching failed") && why.Contains("Win32Exception");

    /// <summary>A refused change can leave a hook in Harmony's list that no feature owns; hooking again would then run it twice.</summary>
    private static bool Clean(Harmony harmony)
    {
        var guard = typeof(Feature).GetMethod("Guard", BindingFlags.NonPublic | BindingFlags.Static);
        var owned = Feature.All.Where(f => f.On).SelectMany(Applied).ToHashSet();
        try
        {
            foreach (var target in Harmony.GetAllPatchedMethods().ToList())
            {
                var info = Harmony.GetPatchInfo(target);
                foreach (var p in info.Prefixes.Concat(info.Postfixes).Where(p => p.owner == harmony.Id && !owned.Contains((target, p.PatchMethod))).ToList())
                    harmony.Unpatch(target, p.PatchMethod);
            }
        }
        catch (Exception ex)
        {
            Log.Write($"Cleaning up before try {_tries + 1} refused: {ex.Message}");
            return false;
        }
        // The core notes a guard before it is set.
        var guarded = Guarded(null);
        lock (guarded)
            guarded.RemoveWhere(t => Harmony.GetPatchInfo(t)?.Finalizers.Any(p => p.owner == harmony.Id && p.PatchMethod == guard) != true);
        return true;
    }

    // Private parts of the shared core, which is not to be edited.
    [UnsafeAccessor(UnsafeAccessorKind.Method, Name = "Apply")] private static extern void Apply(Feature f);
    [UnsafeAccessor(UnsafeAccessorKind.Method, Name = "set_OffReason")] private static extern void SetOffReason(Feature f, string? why);
    [UnsafeAccessor(UnsafeAccessorKind.Field, Name = "_missing")] private static extern ref List<string> MissingOf(Feature f);
    [UnsafeAccessor(UnsafeAccessorKind.Field, Name = "_dependsOn")] private static extern ref Feature[] NeedsOf(Feature f);
    [UnsafeAccessor(UnsafeAccessorKind.Field, Name = "_applied")] private static extern ref List<(MethodBase Target, MethodInfo Patch)> AppliedOf(Feature f);
    [UnsafeAccessor(UnsafeAccessorKind.StaticField, Name = "Guarded")] private static extern ref HashSet<MethodBase> Guarded(Feature? f);
    private static List<string> Missing(Feature f) => MissingOf(f);
    private static Feature[] Needs(Feature f) => NeedsOf(f);
    private static List<(MethodBase Target, MethodInfo Patch)> Applied(Feature f) => AppliedOf(f);
}
