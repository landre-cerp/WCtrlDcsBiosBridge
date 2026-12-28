using System.Text.RegularExpressions;

namespace WCtrlDcsBiosBridge.Services.Diagnostics;

internal enum ExportScriptState
{
    Ok,

    /// <summary>Scripts/DCS-BIOS/BIOS.lua is not there: only part of DCS-BIOS was copied.</summary>
    BiosLuaMissing,

    /// <summary>There is no Scripts/Export.lua at all.</summary>
    ExportLuaMissing,

    /// <summary>Export.lua exists but never mentions DCS-BIOS.</summary>
    LineMissing,

    /// <summary>The DCS-BIOS line is there, commented out.</summary>
    LineCommentedOut,

    /// <summary>Export.lua is there but could not be read.</summary>
    Unreadable
}

/// <summary>What was found in one DCS folder of Saved Games.</summary>
internal sealed record ExportScriptFact(string DcsFolder, ExportScriptState State);

/// <summary>
/// Tells whether DCS is set up to load DCS-BIOS. Read-only on purpose: Export.lua is shared
/// with SimAppPro, Tacview, SRS and others, so the app reports what is wrong with it and
/// leaves the edit to the user.
/// </summary>
internal static class ExportScriptInspector
{
    private static readonly Regex BlockComment = new(
        @"--\[(=*)\[.*?\]\1\]", RegexOptions.Singleline | RegexOptions.Compiled);

    private static readonly Regex LineComment = new(@"--[^\r\n]*", RegexOptions.Compiled);

    // Matches the path rather than the whole dofile() call: the README's line, forward
    // slashes, a quoted string and a pcall wrapper all load DCS-BIOS just as well. The
    // doubled backslash is what a quoted Lua string needs.
    private static readonly Regex BiosReference = new(
        @"DCS-BIOS[\\/]+BIOS\.lua", RegexOptions.IgnoreCase | RegexOptions.Compiled);

    public static ExportScriptFact Inspect(string dcsFolder)
    {
        var scripts = Path.Combine(dcsFolder, "Scripts");

        if (!File.Exists(Path.Combine(scripts, "DCS-BIOS", "BIOS.lua")))
            return new(dcsFolder, ExportScriptState.BiosLuaMissing);

        var exportLua = Path.Combine(scripts, "Export.lua");
        if (!File.Exists(exportLua))
            return new(dcsFolder, ExportScriptState.ExportLuaMissing);

        try
        {
            return new(dcsFolder, Classify(File.ReadAllText(exportLua)));
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            return new(dcsFolder, ExportScriptState.Unreadable);
        }
    }

    public static ExportScriptState Classify(string exportLua)
    {
        // Blocks first: a line comment pattern would eat the "--" that opens one and leave
        // the lines inside it looking live.
        var active = LineComment.Replace(BlockComment.Replace(exportLua, string.Empty), string.Empty);

        if (BiosReference.IsMatch(active)) return ExportScriptState.Ok;

        return BiosReference.IsMatch(exportLua)
            ? ExportScriptState.LineCommentedOut
            : ExportScriptState.LineMissing;
    }

    /// <summary>
    /// The DCS folder a ".../Scripts/DCS-BIOS/doc/json" path belongs to, or null when the
    /// configured path is not laid out that way (a copy of the JSON kept somewhere else).
    /// </summary>
    public static string? DcsFolderFromJsonLocation(string? jsonLocation)
    {
        if (string.IsNullOrWhiteSpace(jsonLocation)) return null;

        var current = new DirectoryInfo(Path.TrimEndingDirectorySeparator(jsonLocation));
        foreach (var expected in new[] { "json", "doc", "DCS-BIOS", "Scripts" })
        {
            if (current is null || !current.Name.Equals(expected, StringComparison.OrdinalIgnoreCase))
                return null;
            current = current.Parent;
        }

        return current?.FullName;
    }
}
