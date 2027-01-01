using System.Net;
using System.Net.Http;
using WCtrlDcsBiosBridge.Services;
using Xunit;

namespace WCtrlDcsBiosBridge.Tests;

/// <summary>
/// Covers the version logic that drives the "update available" banner:
/// <see cref="AppVersionProvider.IsPreRelease"/> and the SemVer comparison used to decide
/// whether a GitHub release is newer than the running build.
/// </summary>
public class VersionTests
{
    [Theory]
    [InlineData("3.7.2-beta", true)]
    [InlineData("v3.7.2-beta", true)]
    [InlineData("3.7.2", false)]
    [InlineData("1.0.0", false)]
    public void IsPreRelease_DetectsDashSuffix(string version, bool expected)
    {
        Assert.Equal(expected, AppVersionProvider.IsPreRelease(version));
    }

    [Theory]
    [InlineData("3.7.3", "3.7.2")]        // patch bump
    [InlineData("3.8.0", "3.7.9")]        // minor bump
    [InlineData("4.0.0", "3.99.99")]      // major bump
    [InlineData("v3.7.2", "3.7.2-beta")]  // release outranks its prerelease
    [InlineData("3.7.2-beta.2", "3.7.2-beta.1")] // numeric prerelease ordering
    public void CompareSemVer_LeftIsNewer(string newer, string older)
    {
        Assert.True(GitHubUpdateService.CompareSemVer(newer, older) > 0);
        Assert.True(GitHubUpdateService.CompareSemVer(older, newer) < 0);
    }

    [Theory]
    [InlineData("3.7.2", "v3.7.2")]       // 'v' prefix is ignored
    [InlineData("3.7.2", "3.7.2+build99")] // build metadata is ignored
    public void CompareSemVer_TreatedAsEqual(string a, string b)
    {
        Assert.Equal(0, GitHubUpdateService.CompareSemVer(a, b));
    }

    [Fact]
    public void CompareSemVer_NewerTagBeatsCurrentBuild()
    {
        // The exact shape used in CheckForUpdatesAsync: latestTag vs currentVersion.
        Assert.True(GitHubUpdateService.CompareSemVer("v3.8.0", "3.7.2") > 0);
    }

    [Theory]
    [InlineData("3.19.0-beta", "v3.20.0", "v3.19.0-beta", true, "v3.20.0")]      // the final version came out
    [InlineData("3.20.0-beta", "v3.20.0", "v3.20.0-beta", true, "v3.20.0")]
    [InlineData("3.21.0-beta", "v3.20.0", "v3.22.0-beta", true, "v3.22.0-beta")] // a newer beta wins
    [InlineData("3.21.0-beta", "v3.20.0", "v3.21.0-beta", false, "v3.21.0-beta")]
    public async Task APrereleaseBuildSeesStableReleasesToo(
        string current, string stable, string prerelease, bool hasUpdate, string latest)
    {
        var result = await CheckAsync(current, UpdateChannel.Prerelease, stable, prerelease);

        Assert.Equal(hasUpdate, result!.HasUpdate);
        Assert.Equal(latest, result.LatestTag);
    }

    [Fact]
    public async Task AStableBuildIgnoresPrereleases()
    {
        var result = await CheckAsync("3.20.0", UpdateChannel.Stable, "v3.20.0", "v3.21.0-beta");

        Assert.False(result!.HasUpdate);
        Assert.Equal("v3.20.0", result.LatestTag);
    }

    private static Task<UpdateCheckResult?> CheckAsync(
        string current, UpdateChannel channel, string stable, string prerelease)
    {
        var http = new HttpClient(new FakeReleases($$"""
            [{"tag_name":"{{stable}}","prerelease":false},
             {"tag_name":"{{prerelease}}","prerelease":true},
             {"tag_name":"v99.0.0","draft":true}]
            """));
        return new GitHubUpdateService("owner", "repo", http).CheckForUpdatesAsync(current, channel);
    }

    /// <summary>Serves the release list, and fails on the "latest" endpoint.</summary>
    private sealed class FakeReleases(string list) : HttpMessageHandler
    {
        protected override Task<HttpResponseMessage> SendAsync(HttpRequestMessage request, CancellationToken ct) =>
            Task.FromResult(request.RequestUri!.AbsolutePath.EndsWith("/latest")
                ? new HttpResponseMessage(HttpStatusCode.NotFound)
                : new HttpResponseMessage(HttpStatusCode.OK) { Content = new StringContent(list) });
    }
}
