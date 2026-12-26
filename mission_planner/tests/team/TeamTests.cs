// SPDX-License-Identifier: Apache-2.0
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Threading;
using System.Threading.Tasks;
using MissionPlanner.Utilities;
using Newtonsoft.Json.Linq;
using NOMAD.MissionPlanner;

internal static partial class TeamTests
{
    private static string _host, _work;
    private static int _checks;

    [STAThread]
    private static int Main(string[] arguments)
    {
        _host = arguments[0]; _work = arguments[1];
        AppDomain.CurrentDomain.AssemblyResolve += (sender, request) =>
        {
            string name = new AssemblyName(request.Name).Name;
            string path = Path.Combine(_host, name + (name == "MissionPlanner" ? ".exe" : ".dll"));
            return File.Exists(path) ? Assembly.LoadFrom(path) : null;
        };
        Directory.CreateDirectory(_work);
        // Do not use the Git identity, sign-in or settings of this computer.
        string identity = Path.Combine(_work, "gitconfig");
        File.WriteAllText(identity, "[user]\n\tname = Test Pilot\n\temail = pilot@example.invalid\n");
        Environment.SetEnvironmentVariable("GIT_CONFIG_GLOBAL", identity);
        try { Run(); Console.WriteLine("PASS team repositories: " + _checks + " checks, local repositories only"); return 0; }
        catch (Exception error) { Console.Error.WriteLine("FAIL: " + error); return 1; }
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void Run()
    {
        Settings.CustomUserDataDirectory = Path.Combine(_work, "data");
        NotificationService.Shared = new NotificationService();
        Addresses();
        Quoting();
        SharedProfileHasNoSecrets();
        LoadKeepsThisComputersValues();
        TwoComputers();
        SameNameInOtherLetters();
        DamagedAircraftDoesNotStopTheOthers();
        Race();
        PublicOrUnreachableRepositoryStops();
        SignInOfThisComputerIsNotPublic();
        InterruptedRunRecovers();
        SettingsFile();
        UnreadableSettings();
        // Mission Planner's message loop gives the windows this context.
        System.Windows.Forms.WindowsFormsSynchronizationContext.AutoInstall = false;
        SynchronizationContext.SetSynchronizationContext(new System.Windows.Forms.WindowsFormsSynchronizationContext());
        AircraftWindow();
        LoadIntoSettings();
        TelemetryCut();
        SamplesFromMissionPlanner();
        FlightRecords();
        FlightIsSentAfterDisconnect();
        FlightsReachTheTeam();
        SlowDiskDoesNotHoldTheWindow();
        foreach (string folder in Directory.GetDirectories(FlightLog.Root)) { Directory.Delete(folder, true); }
        ErrorReports();
    }

    private static void Check(bool condition, string message)
    {
        _checks++;
        if (!condition) { throw new InvalidOperationException(message); }
    }

    private static void Throws<T>(Action action, string text) where T : Exception
    {
        try { action(); }
        catch (T error) { Check(error.Message.Contains(text), "Expected \"" + text + "\", got: " + error.Message); return; }
        throw new InvalidOperationException("Nothing refused: " + text);
    }

    private static T Wait<T>(Task<T> task)
    {
        if (!Task.WhenAny(task, Task.Delay(60000)).GetAwaiter().GetResult().Equals(task)) { throw new TimeoutException("Team operation"); }
        return task.GetAwaiter().GetResult();
    }

    private static string Git(string directory, params string[] arguments)
    {
        var result = Wait(TeamGit.RunAsync(directory, false, TimeSpan.FromSeconds(30), CancellationToken.None, arguments));
        if (!result.Ok) { throw new InvalidOperationException("git " + arguments[0] + ": " + result.Error); }
        return result.Output;
    }

    // A bare repository with a README, as GitHub makes it.
    private static string NewRemote()
    {
        string seed = Path.Combine(_work, "r" + Guid.NewGuid().ToString("N").Substring(0, 6)), bare = seed + ".git";
        Directory.CreateDirectory(seed);
        Git(seed, "init", "--quiet", "--initial-branch=main");
        Git(seed, "config", "user.name", "Seed"); Git(seed, "config", "user.email", "seed@example.invalid");
        File.WriteAllText(Path.Combine(seed, "README.md"), "Team\n");
        // A team can ignore the types of files that NOMAD sends.
        File.WriteAllText(Path.Combine(seed, ".gitignore"), "*.txt\n*.zip\n*.json\n");
        Git(seed, "add", "README.md", ".gitignore"); Git(seed, "commit", "--quiet", "-m", "Seed");
        Git(_work, "clone", "--quiet", "--bare", seed, bare);
        Git(bare, "config", "uploadpack.allowFilter", "true");
        return bare;
    }

    private static TeamRepository Computer(string remote, string name, bool onlyNewFiles = false)
    {
        var repository = new TeamRepository("file:///" + remote.Replace('\\', '/'),
            Path.Combine(_work, name + "-" + Path.GetFileNameWithoutExtension(remote)), false, onlyNewFiles, token => Task.CompletedTask);
        return repository;
    }

    private static NOMADConfig Aircraft(string name = "MegaQuad V1", string url = "rtsp://pilot:w0rd@10.0.0.5:8554/main?profile=1")
    {
        var config = new NOMADConfig { AircraftName = name, SelectedVideoInputName = "Front", ActuatorDefinitions = new JArray() };
        config.VideoInputs.Add(new VideoInputProfile { Name = "Front", Url = url, DetectorModelProfilePath = @"C:\Users\someone\model.json" });
        config.RouterLinks.Add(new LinkConfig { Id = "radio", Name = "Radio", Transport = "COM", Device = "COM7", BaudRate = 57600 });
        return config;
    }

    private static void Addresses()
    {
        Check(TeamRepository.CheckAddress("https://github.com/team/repo/") == "https://github.com/team/repo", "Address was not kept");
        foreach (string address in new[] { "", "github.com/team/repo", "http://github.com/team/repo", "https://user@github.com/team/repo",
            "https://ghp_secret:x@github.com/team/repo", "https://github.com/", "https://github.com/a/b?token=1", "--upload-pack=calc", "ext::sh -c calc", @"C:\repo" })
        { Throws<FormatException>(() => TeamRepository.CheckAddress(address), "Enter an address"); }
    }

    private static void Quoting()
    {
        string directory = Path.Combine(_work, "quoting"); Directory.CreateDirectory(directory);
        Git(directory, "init", "--quiet");
        foreach (string text in new[] { "plain", "two words", "a \"quote\"", @"end\", @"end \", @"a\""b", "é → ü", "$(x) %PATH% & | ;", "" })
        {
            Git(directory, "config", "test.value", text);
            Check(File.ReadAllText(Path.Combine(directory, ".git", "config")).Contains("value =") &&
                Git(directory, "config", "--get", "test.value") == text.Trim(), "Git received a different text: " + text);
        }
    }

    private static void SharedProfileHasNoSecrets()
    {
        var shared = TeamProfiles.Share(Aircraft());
        string text = shared.Profile.ToString();
        Check(!text.Contains("w0rd") && !text.Contains("pilot") && !text.Contains("someone"), "A shared profile kept a password or a local path: " + text);
        Check(text.Contains("rtsp://10.0.0.5:8554/main?profile=1") && shared.NeedsSignIn.Single() == "Front", "The address or its sign-in mark was lost");
        Check(!text.Contains("COM7"), "A shared profile kept the port of one computer");
        // The editors keep a camera and a port after a change to a different type.
        var changed = Aircraft();
        changed.VideoInputs[0].CaptureDevicePath = @"\\?\usb#vid_9";
        changed.RouterLinks[0].Transport = "UDP"; changed.RouterLinks[0].BindAddress = "192.168.7.31";
        text = TeamProfiles.Share(changed).Profile.ToString();
        Check(!text.Contains("vid_9") && !text.Contains("COM7") && !text.Contains("192.168.7.31"), "A shared profile kept a value of one computer: " + text);
        Check(TeamProfiles.Share(Aircraft(url: "udp://@:5600")).NeedsSignIn.Count == 0 && TeamProfiles.WithoutSignIn("udp://@:5600") == "udp://@:5600",
            "A normal UDP address was handled as a sign-in");
        foreach (string url in new[] { "rtsp://10.0.0.5/user=admin_password=x", "rtsp://10.0.0.5/live?token=abc", "rtsp://10.0.0.5/live?PWD=1",
            "http://10.0.0.5/video?usr=admin&psw=1234", "http://10.0.0.5/v?loginuse=a&loginpas=b", "http://10.0.0.5/v?u=admin&p=1234", "rtsp://10.0.0.5/user=admin&x" })
        { Throws<FormatException>(() => TeamProfiles.Share(Aircraft(url: url)), "can contain a password"); }
        foreach (string name in new[] { "..", "a/b", @"a\b", "CON", "com1.x", "name.", " x", "a:b", "x*", "", ".git" })
        { Throws<FormatException>(() => TeamProfiles.FolderName(name), "aircraft name"); }
        Check(TeamProfiles.FolderName("MAD-26 VTOL (v1.2)") == "aircraft/MAD-26 VTOL (v1.2)" && TeamProfiles.FolderName("É") == "aircraft/É", "A normal aircraft name was refused");
        Check(TeamProfiles.WithoutSignIn("udp://127.0.0.1:5600") == "udp://127.0.0.1:5600" &&
            TeamProfiles.WithoutSignIn("rtsp://h/a@b") == "rtsp://h/a@b" &&
            TeamProfiles.WithoutSignIn("rtsp://pilot:p@ss:w0rd@h:1/a") == "rtsp://h:1/a" && TeamProfiles.WithoutSignIn("") == "", "An address without a sign-in changed");
    }

    private static void LoadKeepsThisComputersValues()
    {
        var shared = TeamProfiles.Share(Aircraft());
        var notes = new List<string>();
        var config = TeamProfiles.ForThisComputer(shared, null, notes);
        Check(config.VideoInputs[0].Url == "rtsp://10.0.0.5:8554/main?profile=1" && notes.Count == 3 &&
            notes[0].Contains("password") && notes[1].Contains("detector model") && notes[2].Contains("COM port"), "A new computer was not told what is missing: " + string.Join("|", notes));
        var own = Aircraft(); own.RouterLinks[0].Device = "COM3"; own.VideoInputs[0].DetectorModelProfilePath = @"D:\mine.json";
        notes.Clear(); config = TeamProfiles.ForThisComputer(shared, own, notes);
        Check(config.VideoInputs[0].Url == own.VideoInputs[0].Url && config.VideoInputs[0].DetectorModelProfilePath == @"D:\mine.json" &&
            config.RouterLinks[0].Device == "COM3" && notes.Count == 0, "This computer's own values were replaced");
        Check(TeamProfiles.Differences(shared.Profile, TeamProfiles.Share(own).Profile).Count == 0, "The own values of a computer look like a team change");
        string mask = new string('a', 100);
        Check(TeamProfiles.Differences(JObject.Parse("{\"x\":\"" + mask + "b\"}"), JObject.Parse("{\"x\":\"" + mask + "c\"}")).Count == 1, "A change at the end of a long value was hidden");
        own.VideoInputs[0].Url = "rtsp://pilot:x@10.9.9.9/other";
        config = TeamProfiles.ForThisComputer(shared, own, notes);
        Check(!config.VideoInputs[0].Url.Contains("pilot") && notes.Count == 1, "A password went to a different camera address");
        var network = Aircraft(); network.RouterLinks[0].Transport = "UDP"; network.RouterLinks[0].Port = 14550; network.RouterLinks[0].BindAddress = "192.168.7.31";
        notes.Clear(); config = TeamProfiles.ForThisComputer(TeamProfiles.Share(network), null, notes);
        Check(config.RouterLinks[0].BindAddress == "192.0.2.1" && notes.Any(note => note.Contains("local bind address")), "A new computer was not told to enter its address: " + string.Join("|", notes));
        config = TeamProfiles.ForThisComputer(TeamProfiles.Share(network), network, notes);
        Check(config.RouterLinks[0].BindAddress == "192.168.7.31", "The own address was replaced");
        network.RouterLinks[0].BindAddress = "0.0.0.0"; notes.Clear();
        config = TeamProfiles.ForThisComputer(TeamProfiles.Share(network), null, notes);
        Check(config.RouterLinks[0].BindAddress == "0.0.0.0" && !notes.Any(note => note.Contains("address")), "A normal bind address was handled as an own value");
        var stick = Aircraft(); stick.Inputs = JArray.Parse("[{\"Id\":\"a\",\"Name\":\"Drop\",\"Enabled\":true,\"Device\":\"Stick A\",\"Source\":\"Button\",\"Action\":\"drop:activate\"}]");
        notes.Clear(); config = TeamProfiles.ForThisComputer(TeamProfiles.Share(stick), Aircraft(), notes);
        Check(notes.Single().Contains("Connect the joystick \"Stick A\"") && (string)config.Inputs[0]["Device"] == "Stick A", "A new joystick was not named: " + string.Join("|", notes));
        notes.Clear(); TeamProfiles.ForThisComputer(TeamProfiles.Share(stick), stick, notes);
        Check(notes.Count == 0, "A known joystick got a note: " + string.Join("|", notes));
        var camera = Aircraft();
        camera.VideoInputs[0].SourceType = "Camera"; camera.VideoInputs[0].CaptureDevicePath = @"\\?\usb#vid_1&pid_2#global";
        notes.Clear(); TeamProfiles.ForThisComputer(TeamProfiles.Share(camera), null, notes);
        Check(!TeamProfiles.Share(camera).Profile.ToString().Contains("vid_1"), "A shared profile kept the camera of one computer");
        Check(notes.Any(note => note.Contains("Select the camera")), "A new computer was not told to select its camera: " + string.Join("|", notes));
        shared.Profile["Unknown"] = 1;
        Throws<Newtonsoft.Json.JsonException>(() => TeamProfiles.ForThisComputer(shared, null, notes), "Unknown");
    }

    private static void TwoComputers()
    {
        string remote = NewRemote();
        var first = Computer(remote, "first"); var second = Computer(remote, "second");
        var none = CancellationToken.None;
        Check(Wait(TeamProfiles.ListAsync(first, none)).Count == 0, "A new repository had aircraft");
        Throws<FormatException>(() => Wait(TeamProfiles.SaveAsync(first, Aircraft(), null, " ", null, none)), "reason");
        string saved = Wait(TeamProfiles.SaveAsync(first, Aircraft(), null, "First setup", "RC5_OPTION,153\n", none)).Version;
        var seen = Wait(TeamProfiles.ListAsync(second, none)).Single();
        Check(seen.AircraftName == "MegaQuad V1" && seen.Reason == "First setup" && seen.SavedBy == "Test Pilot" && seen.SavedAt.EndsWith("UTC") &&
            seen.Parameters == "RC5_OPTION,153\n" && seen.Version == saved, "The second computer did not get the aircraft");
        string commits = Git(remote, "rev-list", "--count", "main");
        Check(Wait(TeamProfiles.SaveAsync(second, Aircraft(), seen.Version, "Same", null, none)).Version == saved &&
            Git(remote, "rev-list", "--count", "main") == commits, "A save without a change made a commit");

        var changed = Aircraft(); changed.VideoInputs[0].LatencyMs = 250;
        var lines = TeamProfiles.Differences(seen.Profile, TeamProfiles.Share(changed).Profile);
        Check(lines.Count == 1 && lines[0].Contains("LatencyMs: 100 → 250"), "Differences are wrong: " + string.Join("|", lines));
        Check(Wait(TeamProfiles.SaveAsync(second, changed, seen.Version, "More latency", null, none)).Version != saved, "The change was not sent");
        // The first computer still has the old version in mind.
        Throws<InvalidOperationException>(() => Wait(TeamProfiles.SaveAsync(first, Aircraft(), seen.Version, "Old", null, none)), "team version changed");
        Throws<InvalidOperationException>(() => Wait(TeamProfiles.SaveAsync(first, Aircraft(), null, "Old", null, none)), "team version changed");
        var latest = Wait(TeamProfiles.ListAsync(first, none)).Single();
        Check((int)latest.Profile["VideoInputs"][0]["LatencyMs"] == 250 && latest.Parameters == seen.Parameters, "A refused save changed the team version");
        string withParameters = Wait(TeamProfiles.SaveAsync(first, changed, latest.Version, "Tuning", "RC5_OPTION,0\n", none)).Version;
        latest = Wait(TeamProfiles.ListAsync(second, none)).Single();
        Check(withParameters != seen.Version && latest.Version == withParameters && latest.Reason == "Tuning", "A parameter change kept the old reason: " + latest.Reason);
        Check(string.Join("|", TeamParameters.Differences("A,1\nB,2\n", "B,3\nC,4\n")) == "A: 1 → not there|B: 2 → 3|C: not there → 4", "Parameter differences are wrong");
        Check(TeamParameters.Differences("A,1\nA,2\nnot a line\n", "A,2\n").Count == 0, "A repeated parameter was not read as in Mission Planner");
        Check(TeamParameters.Format(new Dictionary<string, double> { ["B"] = 0.1f, ["A"] = 3, ["STAT_BOOTCNT"] = 7 }) == "A,3\nB,0.1\n", "The parameter file has the wrong format");
        var open = Aircraft(url: "rtsp://10.0.0.5:8554/main?profile=1"); open.VideoInputs[0].LatencyMs = 250;
        string noSignIn = Wait(TeamProfiles.SaveAsync(first, open, latest.Version, "No camera password", null, none)).Version;
        Check(noSignIn != latest.Version && Wait(TeamProfiles.ListAsync(second, none)).Single().NeedsSignIn.Count == 0, "A change of the sign-in mark was not sent");
        Throws<InvalidOperationException>(() => Wait(TeamProfiles.SaveAsync(second, Aircraft(), latest.Version, "Old", null, none)), "team version changed");
        Check(!Git(remote, "log", "-p", "--all").Contains("w0rd"), "A password is in the repository history");
    }

    // Windows sees "Megaquad V1" and "MegaQuad V1" as one folder, and Git does not.
    private static void SameNameInOtherLetters()
    {
        string remote = NewRemote(); var none = CancellationToken.None;
        var first = Computer(remote, "upper"); var second = Computer(remote, "lower");
        string version = Wait(TeamProfiles.SaveAsync(first, Aircraft(), null, "First", null, none)).Version;
        var mine = Aircraft("Megaquad V1"); mine.VideoInputs[0].LatencyMs = 250;
        Wait(TeamProfiles.SaveAsync(second, mine, version, "Other letters", "A,1\n", none));
        var team = Wait(TeamProfiles.ListAsync(first, none)).Single();
        Check((int)team.Profile["VideoInputs"][0]["LatencyMs"] == 250 && team.Parameters == "A,1\n" && team.Reason == "Other letters",
            "A save with other letters in the name did not reach the team");
    }

    // For example after a person changed a file on the web page.
    private static void DamagedAircraftDoesNotStopTheOthers()
    {
        string remote = NewRemote(); var none = CancellationToken.None;
        var computer = Computer(remote, "damaged");
        Wait(TeamProfiles.SaveAsync(computer, Aircraft(), null, "First", null, none));
        foreach (string text in new[] { "{ \"AircraftName\": ", "{}", "{ \"AircraftName\": \"Different\", \"Profile\": {} }" })
        {
            Wait(computer.PublishAsync("Damage", root =>
            {
                Directory.CreateDirectory(Path.Combine(root, "aircraft", "Broken"));
                File.WriteAllText(Path.Combine(root, "aircraft", "Broken", TeamProfiles.ProfileFile), text);
                return new[] { "aircraft/Broken/" + TeamProfiles.ProfileFile };
            }, none));
            var team = Wait(TeamProfiles.ListAsync(computer, none));
            var broken = team.Single(item => item.AircraftName == "Broken");
            Check(team.Single(item => item.AircraftName == "MegaQuad V1").Problem == null && broken.Problem.Contains("\"Broken\" cannot be read"),
                "A damaged aircraft stopped the others, or it has no name: " + broken.Problem);
            Check(Wait(TeamProfiles.SaveAsync(computer, Aircraft("Broken"), broken.Version, "Repair", null, none)).Problem == null &&
                Wait(TeamProfiles.ListAsync(computer, none)).All(item => item.Problem == null), "A new save did not repair the aircraft");
        }
    }

    // Another computer sends between our refresh and our push.
    private static void Race()
    {
        string remote = NewRemote();
        var first = Computer(remote, "racer"); var second = Computer(remote, "other");
        int runs = 0;
        bool sent = Wait(first.PublishAsync("First", root =>
        {
            if (++runs == 1) { Wait(second.PublishAsync("Second", other => Write(other, "b.txt"), CancellationToken.None)); }
            return Write(root, "a.txt");
        }, CancellationToken.None));
        Check(sent && runs == 2 && Git(remote, "ls-tree", "--name-only", "main") == ".gitignore\nREADME.md\na.txt\nb.txt", "A race lost a file after " + runs + " runs");
        using (new FileStream(first.Folder + ".lock", FileMode.OpenOrCreate, FileAccess.ReadWrite, FileShare.None))
        { Throws<IOException>(() => Wait(first.ReadAsync(root => 0, CancellationToken.None)), "already uses"); }
    }

    private static string[] Write(string root, string name) { File.WriteAllText(Path.Combine(root, name), name); return new[] { name }; }

    private static void PublicOrUnreachableRepositoryStops()
    {
        string remote = NewRemote();
        // The real check: a repository that opens without a sign-in is public.
        var open = new TeamRepository("file:///" + remote.Replace('\\', '/'), Path.Combine(_work, "open"), false, false, null);
        Throws<InvalidOperationException>(() => Wait(open.PublishAsync("x", root => Write(root, "x"), CancellationToken.None)), "is public");
        var gone = new TeamRepository("https://no-such-host.invalid/a/b", Path.Combine(_work, "gone"), false, false, null);
        Throws<IOException>(() => Wait(gone.PublishAsync("x", root => Write(root, "x"), CancellationToken.None)), "cannot be reached");
        Check(Git(remote, "ls-tree", "--name-only", "main") == ".gitignore\nREADME.md", "A refused repository received a file");
        // The folder of a flight at 14:03 contains the number of an HTTP error.
        string refused = TeamRepository.Explain(new GitResult { ExitCode = 1, Error = "remote: error: File flights/2027/2027-02-14/1403-Quad/telemetry.tlog.zip " +
            "is 120.00 MB; this exceeds the limit\nerror: failed to push some refs" });
        Check(refused.Contains("exceeds the limit"), "The reason of the server was hidden: " + refused);
        string denied = TeamRepository.Explain(new GitResult { ExitCode = 128, Error = "fatal: unable to access 'https://github.com/a/b/': The requested URL returned error: 403" });
        Check(denied.Contains("ask for access"), "A missing right was not explained: " + denied);
        // Newer Git versions say this in place of "could not read Username".
        string signIn = TeamRepository.Explain(new GitResult { ExitCode = 128, Error = "fatal: unable to get password from user" });
        Check(signIn.Contains("not signed in"), "A missing sign-in was not explained: " + signIn);
    }

    // A server that shows its repository only after a sign-in, as GitHub does for a private one.
    private static void ServePrivate(TcpListener server, string commit)
    {
        while (true)
        {
            try
            {
                using (var client = server.AcceptTcpClient())
                using (var stream = client.GetStream())
                {
                    var reader = new StreamReader(stream);
                    string request = reader.ReadLine() ?? "", line;
                    bool signedIn = false;
                    while (!string.IsNullOrEmpty(line = reader.ReadLine()))
                    { signedIn |= line.StartsWith("Authorization:", StringComparison.OrdinalIgnoreCase); }
                    string body = request.Contains("/HEAD") ? "ref: refs/heads/main\n" : commit + "\trefs/heads/main\n";
                    var answer = System.Text.Encoding.ASCII.GetBytes(signedIn
                        ? "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nConnection: close\r\nContent-Length: " + body.Length + "\r\n\r\n" + body
                        : "HTTP/1.1 401 Unauthorized\r\nWWW-Authenticate: Basic realm=\"team\"\r\nConnection: close\r\nContent-Length: 0\r\n\r\n");
                    stream.Write(answer, 0, answer.Length);
                }
            }
            catch (IOException) { } // Git closed the connection.
            catch (SocketException) { return; } // The test stopped the server.
            catch (ObjectDisposedException) { return; }
        }
    }

    private static void SignInOfThisComputerIsNotPublic()
    {
        string remote = NewRemote(), home = Path.Combine(_work, "home"), settings = Path.Combine(home, "gitconfig");
        string oldSettings = Environment.GetEnvironmentVariable("GIT_CONFIG_GLOBAL"), oldHome = Environment.GetEnvironmentVariable("HOME");
        Directory.CreateDirectory(home);
        var server = new TcpListener(IPAddress.Loopback, 0);
        server.Start();
        string address = "http://127.0.0.1:" + ((IPEndPoint)server.LocalEndpoint).Port;
        var serving = Task.Run(() => ServePrivate(server, Git(remote, "rev-parse", "HEAD")));
        // Git on this computer reads the repository, but only with the sign-in in its settings.
        void Private(string name, string text, string netrc = "", string at = null)
        {
            at = at ?? address + "/team/repository";
            File.WriteAllText(settings, text);
            foreach (string file in new[] { ".netrc", "_netrc" }) { File.WriteAllText(Path.Combine(home, file), netrc); }
            Check(Git(_work, "ls-remote", "--heads", at).Contains("refs/heads/main"), name + ": the sign-in of the test does not work");
            var repository = new TeamRepository(at, Path.Combine(_work, "private"), false, false, null);
            var check = repository.RequirePrivateAsync(CancellationToken.None);
            Check(Task.WhenAny(check, Task.Delay(60000)).GetAwaiter().GetResult() == check && check.Exception == null,
                name + ": " + check.Exception?.GetBaseException().Message);
        }
        try
        {
            Environment.SetEnvironmentVariable("GIT_CONFIG_GLOBAL", settings);
            Environment.SetEnvironmentVariable("HOME", home);
            const string header = "[http]\n\textraHeader = Authorization: Basic cGlsb3Q6eA==\n";
            Private("header", header);
            Private("other address", "[url \"file:///" + remote.Replace('\\', '/') + "\"]\n\tinsteadOf = " + address + "/team/repository\n");
            Private(".netrc", "", "machine 127.0.0.1 login pilot password x\n");
            // Without the proxy of this computer, Git cannot find this server.
            Private("proxy", header + "\tproxy = " + address + "\n", at: "http://team.invalid/team/repository");
        }
        finally
        {
            Environment.SetEnvironmentVariable("GIT_CONFIG_GLOBAL", oldSettings);
            Environment.SetEnvironmentVariable("HOME", oldHome);
            server.Stop();
        }
        Check(serving.Wait(5000), "The test server did not stop");
    }

    private static void InterruptedRunRecovers()
    {
        string remote = NewRemote();
        var repository = Computer(remote, "interrupted", onlyNewFiles: true);
        Wait(repository.PublishAsync("One", root => Write(root, "one.txt"), CancellationToken.None));
        File.WriteAllText(Path.Combine(repository.Folder, ".git", "index.lock"), "");
        File.WriteAllText(Path.Combine(repository.Folder, "README.md"), "local edit");
        File.WriteAllText(Path.Combine(repository.Folder, "left.txt"), "left over");
        string directory = "flights/2027/2027-02-14";
        Check(Wait(repository.PublishAsync("Two", root =>
        {
            Directory.CreateDirectory(Path.Combine(root, directory));
            return Write(root, directory + "/two.txt");
        }, CancellationToken.None)), "The cache did not recover");
        Check(Git(remote, "ls-tree", "-r", "--name-only", "main") == ".gitignore\nREADME.md\n" + directory + "/two.txt\none.txt" &&
            Git(remote, "show", "main:README.md") == "Team", "Left-over local files reached the team");
        var other = Computer(remote, "newfiles", onlyNewFiles: true);
        Check(Wait(other.ReadAsync(root => !Directory.Exists(Path.Combine(root, "flights")), CancellationToken.None)), "A log computer got the files of others");
        Check(new TeamRepository("https://example.invalid/a/b", false).Folder != new TeamRepository("https://example.invalid/a/b", false, true).Folder,
            "The profiles would use a copy that does not show the aircraft of the team");
        // Cancel Git while it runs: it must end, and its unfinished copy must go away.
        using (var stop = new CancellationTokenSource())
        {
            var running = TeamGit.RunAsync(_work, false, TimeSpan.FromSeconds(60), stop.Token, "-c", "alias.slow=!sleep 45", "slow");
            Thread.Sleep(1500); stop.Cancel();
            var clock = System.Diagnostics.Stopwatch.StartNew();
            try { Wait(running); throw new InvalidOperationException("Git was not stopped"); }
            catch (OperationCanceledException) { Check(clock.ElapsedMilliseconds < 8000, "Git stopped too late"); }
        }
        string empty = Path.Combine(_work, "empty.git");
        Git(_work, "init", "--quiet", "--bare", "--initial-branch=trunk", empty);
        var early = Computer(empty, "early");
        Throws<IOException>(() => Wait(early.ReadAsync(root => 0, CancellationToken.None)), "is empty");
        Check(Directory.GetDirectories(_work, "early-*").Length == 0, "A failed first copy stayed on the disk");
        string seed = Path.Combine(_work, Path.GetFileNameWithoutExtension(remote));
        Git(seed, "push", "--quiet", "file:///" + empty.Replace('\\', '/'), "main:trunk");
        Check(Wait(early.ReadAsync(root => File.Exists(Path.Combine(root, "README.md")), CancellationToken.None)), "The first README did not make the repository usable");
        Git(empty, "branch", "-m", "trunk", "main");
        Throws<IOException>(() => Wait(early.ReadAsync(root => 0, CancellationToken.None)), "changed. Try again");
        Check(Wait(early.ReadAsync(root => File.Exists(Path.Combine(root, "README.md")), CancellationToken.None)), "A renamed main branch blocked the computer");
        using (var cancelled = new CancellationTokenSource())
        {
            cancelled.Cancel();
            try { Wait(Computer(remote, "cancelled").ReadAsync(root => 0, cancelled.Token)); throw new InvalidOperationException("Not cancelled"); }
            catch (OperationCanceledException) { _checks++; }
        }
        Check(Wait(Computer(remote, "cancelled").ReadAsync(root => File.Exists(Path.Combine(root, "README.md")), CancellationToken.None)), "A cancelled first copy stayed broken");
    }

    // The settings can fail while NOMAD records flights. The text must then not say that it stopped.
    private static void UnreadableSettings()
    {
        string folder = NOMADStorage.PluginsDirectory, file = Path.Combine(folder, "nomad_team.json");
        var shared = NotificationService.Shared;
        using (var logs = new FlightLogs("test", canSignIn => throw new InvalidOperationException("The test does not send")))
        {
            Directory.CreateDirectory(folder); File.WriteAllText(file, "{ broken");
            try
            {
                foreach (var used in new[] { logs, null })
                foreach (bool locked in new[] { false, true })
                using (var service = new NotificationService())
                using (locked ? new FileStream(file, FileMode.Open, FileAccess.Read, FileShare.None) : null)
                {
                    NotificationService.Shared = service;
                    var plugin = new NOMADPlugin();
                    typeof(NOMADPlugin).GetField("_flights", Hidden).SetValue(plugin, used);
                    typeof(NOMADPlugin).GetMethod("ApplyFlightLogSettings", Hidden).Invoke(plugin, null);
                    string text = service.Notifications.Single().Message;
                    Check(ReferenceEquals(Field<FlightLogs>(plugin, "_flights"), used) && text.Contains("nomad_team.json") &&
                        !text.Contains("\\") && text.StartsWith(used == null ? "NOMAD does not record flights. " :
                        "NOMAD did not read the team settings. It continues to use the earlier flight log repository. "),
                        "Unreadable settings show: " + text);
                }
            }
            finally { NotificationService.Shared = shared; File.Delete(file); }
        }
    }

    private static void SettingsFile()
    {
        Check(TeamSettings.Load().ConfigurationRepository == "", "Team repositories are not off by default");
        new TeamSettings { ConfigurationRepository = " https://github.com/team/config/ " }.Save();
        var loaded = TeamSettings.Load();
        Check(loaded.ConfigurationRepository == "https://github.com/team/config", "Team settings did not round trip");
        loaded.SetSynced("MegaQuad V1", "one"); loaded.Save(); loaded = TeamSettings.Load();
        Check(loaded.SyncedVersion("megaquad v1") == "one" && loaded.SyncedVersion("Other") == null, "The team version was not kept");
        loaded.SetConfigurationRepository("https://github.com/team/config/");
        Check(loaded.SyncedVersion("MegaQuad V1") == "one", "The same address removed the team versions");
        loaded.SetConfigurationRepository("https://github.com/team/other");
        Check(loaded.SyncedVersion("MegaQuad V1") == null, "Another repository kept the old versions");
        Throws<FormatException>(() => new TeamSettings { ConfigurationRepository = "https://token@github.com/a/b" }.Save(), "no user name or token");
    }
}
