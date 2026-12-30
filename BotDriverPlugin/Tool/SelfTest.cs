using TrackGeometry;
using System.Numerics;
using BotDriverPlugin.Core;

namespace BotDriverTool;

/// <summary>Offline checks of the racing AI core that need no game files (synthetic track).</summary>
public static class SelfTest
{
    private static int _failed;

    public static int Run(Options o)
    {
        Check("ACD key ks_mercedes_amg_gt3", AcdReader.CreateKey("ks_mercedes_amg_gt3") == "134-108-37-104-150-205-64-52");
        Check("ACD key bmw_z4_gt3", AcdReader.CreateKey("bmw_z4_gt3") == "192-129-197-37-144-179-73-52");
        Check("ACD key abarth500", AcdReader.CreateKey("abarth500") == "7-248-6-221-246-250-21-49");

        var points = SyntheticTrack();
        var ms = new MemoryStream();
        FastLaneFile.Write(ms, points);
        ms.Position = 0;
        var read = FastLaneFile.Read(ms);
        Check("fast_lane.ai roundtrip", read.Length == points.Length && Vector3.Distance(read[123].Position, points[123].Position) < 1e-4f
                                        && MathF.Abs(read[50].SideLeft - points[50].SideLeft) < 1e-5f);

        var line = new RacingLine(read);
        Check($"line length {line.Length:F0} m", MathF.Abs(line.Length - ExpectedLength) < 5);
        // the synthetic line hugs the left edge (SideLeft small) in the left-hand corners
        int apex = line.IndexAt(600 + MathF.PI * 80 / 2);
        Check($"corner curvature {1 / MathF.Abs(line.Curvature[apex]):F0} m (80 expected)", MathF.Abs(1 / MathF.Abs(line.Curvature[apex]) - 80) < 8);
        Check("inside of the corner has less room", MathF.Min(line.RoomPlus[apex], line.RoomMinus[apex]) < 2.5f);

        // projection
        var p = line.PositionAt(300, 1.5f);
        var proj = line.Project(p);
        Check("projection", MathF.Abs(proj.S - 300) < 0.5f && MathF.Abs(proj.Offset - 1.5f) < 0.1f);

        // race
        var world = new RaceWorld(line, new RaceWorldSettings { Seed = 7 });
        var rng = new Random(3);
        for (int i = 0; i < 10; i++)
        {
            world.Bots.Add(new RaceBot
            {
                Id = i,
                Name = $"Bot {i}",
                Car = new CarSpec(),
                // slowest bots in front so the faster ones have to overtake
                Driver = DriverProfile.FromLevel(82 + i * 2f, 60)
            });
        }
        world.PlaceOnGrid(world.Bots);
        world.TraceBotId = o.Int("trace", -1);
        world.Trace = Console.WriteLine;
        world.StartRace(0);
        int laps = 0;
        world.LapCompleted += (_, _) => laps++;

        float maxPen = 0;
        int overlapFrames = 0;
        double t = 0;
        world.Advance(0);
        while (t < 900 && world.Bots.Any(b => b.LapsCompleted < 5))
        {
            t += 0.05;
            world.Advance(t);
            foreach (var a in world.Bots)
            foreach (var b in world.Bots)
            {
                if (a.Id >= b.Id) continue;
                float ds = MathF.Abs(line.Delta(line.WrapS((float)a.Distance), line.WrapS((float)b.Distance)));
                float lp = (a.Car.Length + b.Car.Length) / 2 - ds;
                float wp = (a.Car.Width + b.Car.Width) / 2 - MathF.Abs(a.Offset - b.Offset);
                if (lp > 0.05f && wp > 0.05f)
                {
                    overlapFrames++;
                    maxPen = MathF.Max(maxPen, MathF.Min(lp, wp));
                }
            }
        }

        if (o.Has("verbose"))
            foreach (var b in world.Bots.OrderByDescending(b => b.Distance))
                Console.WriteLine($"  {b.Name} lvl {b.Driver.Level:F0} best {b.BestLapSeconds:F2} ovt {b.Overtakes} att {b.OvertakeAttempts} noroom {b.OvertakeNoRoom} giveup {b.OvertakeGiveUps}");
        Check($"all bots finished 5 laps ({laps} laps in {t:F0} s)", world.Bots.All(b => b.LapsCompleted >= 5));
        int overtakes = world.Bots.Sum(b => b.Overtakes);
        Check($"overtakes happen ({overtakes})", overtakes > 0);
        Check($"no deep overlaps (max {maxPen:F2} m, {overlapFrames} frames)", maxPen < 0.5f);
        var fastest = world.Bots.OrderBy(b => b.BestLapSeconds).First();
        Check($"best lap by a strong driver ({fastest.Name}, level {fastest.Driver.Level:F0}, {fastest.BestLapSeconds:F1} s)", fastest.Driver.Level >= 89);

        // pose sanity
        var pose = world.GetPose(world.Bots[0]);
        Check("pose finite", !float.IsNaN(pose.Position.X) && !float.IsNaN(pose.Rotation.X) && pose.Gear >= 1);
        // a new session: old sideways motion must not turn the car on the grid
        var gb = world.Bots[1];
        gb.LateralSpeed = 3;
        world.PlaceAtGridSlot(gb, 0);
        float gridDeg = world.HeadingError(gb, world.GetPose(gb));
        Check($"straight on the grid after a slide ({gridDeg:F1}°)", gridDeg < 3);

        // strength distribution: 80 +/- 10 over 5 bots -> 70, 75, 80, 85, 90 (shuffled)
        var dist = StrengthCalibration.Distribute(5, 80, 10, false, new Random(1)).OrderBy(x => x).ToArray();
        Check($"strength spread [{string.Join(", ", dist)}]", dist.SequenceEqual(new[] { 70f, 75f, 80f, 85f, 90f }));
        var calib = StrengthCalibration.Measure(line, new CarSpec(), new RaceWorldSettings());
        float p95 = calib.PaceFor(95), p90 = calib.PaceFor(90);
        Check($"calibration 100 % = {calib.BestLap:F1} s, 95 % -> pace {p95:F3}, 90 % -> pace {p90:F3}", p95 < 1 && p90 < p95 && p90 > 0.5f);
        float lap95 = StrengthCalibration.FlyingLap(line, new CarSpec(), p95, new RaceWorldSettings());
        Check($"95 % drives {lap95:F1} s (target {calib.LapTimeFor(95):F1} s)", MathF.Abs(lap95 - calib.LapTimeFor(95)) < 1.0f);

        // pit stops: pit lane parallel to the first straight, heavy fuel use
        FlagTest(line);
        HumanTest(line);
        QueueTest(line);
        BodyTest(line);
        WeightTest(line);
        StuckTest(line);
        PitTest(line);
        PlayerInPitsTest(line);
        PassingThePitsTest(line);
        SlowPlayerTest(line);
        BesidePlayerTest(line);
        EdgeTest(line);
        CloneTest(line);
        TyreTest(line);
        RacecraftTest(line);

        Console.WriteLine(_failed == 0 ? "SELFTEST OK" : $"SELFTEST FAILED ({_failed})");
        return _failed == 0 ? 0 : 3;
    }

    private static void FlagTest(RacingLine line)
    {
        // blue flag: a much faster car a lap ahead comes up behind a slow bot
        var world = new RaceWorld(line, new RaceWorldSettings { Seed = 3, BlueFlags = true, YellowFlags = true, RaceStartTime = 0 });
        var slow = new RaceBot { Id = 0, Name = "Slow", Car = new CarSpec(), Driver = DriverProfile.FromLevel(60, 50) };
        var fast = new RaceBot { Id = 1, Name = "Fast", Car = new CarSpec(), Driver = DriverProfile.FromLevel(100, 50) };
        world.Bots.Add(slow);
        world.Bots.Add(fast);
        world.PlaceOnGrid(world.Bots);
        world.StartRace(0);
        fast.LapsCompleted = 1;
        slow.Distance += 120;
        slow.Speed = fast.Speed = 30;
        double t = 0;
        world.Advance(0);
        bool indicated = false, passed = false;
        while (t < 200 && !passed)
        {
            t += 0.05;
            world.Advance(t);
            indicated |= slow.Indicator != 0;
            passed = fast.Distance - slow.Distance > 30 && fast.Distance - slow.Distance < line.Length / 2;
        }
        Check($"blue flag: lapped bot indicates and lets the leader through ({t:F0} s)", indicated && passed);

        // yellow flag: a stopped car on the track
        var w2 = new RaceWorld(line, new RaceWorldSettings { Seed = 4, YellowFlags = true, RaceStartTime = -100 });
        var bot = new RaceBot { Id = 0, Name = "Y", Car = new CarSpec(), Driver = DriverProfile.FromLevel(95, 50) };
        w2.Bots.Add(bot);
        w2.PlaceOnGrid(w2.Bots);
        w2.StartRace(0);
        var ext = w2.GetOrAddExternal(99);
        var wreck = line.PositionAt(line.WrapS((float)bot.Distance + 600), line.RoomPlus[line.IndexAt(line.WrapS((float)bot.Distance + 600))] - 1.5f);
        bool hazards = false, crash = false;
        t = 0;
        while (t < 40)
        {
            t += 0.05;
            w2.UpdateExternal(ext, wreck, Vector3.Zero);
            w2.Advance(t);
            var pose = w2.GetPose(bot);
            hazards |= pose.Hazards;
            crash |= Vector3.Distance(pose.Position, wreck) < 1.5f;
        }
        Check($"yellow flag: hazards on near the stopped car, no crash", hazards && !crash);
    }

    /// <summary>Records a "player" (a bot with its own pace and a line 1.5 m to the side), builds a clone and races it.</summary>
    private static void CloneTest(RacingLine line)
    {
        var world = new RaceWorld(line, new RaceWorldSettings { Seed = 21, HumanErrors = false, RaceStartTime = -100 });
        var player = new RaceBot { Id = 0, Name = "Player", Car = new CarSpec(), Driver = new DriverProfile { Pace = 0.8f, Aggression = 0, Consistency = 1 } };
        world.Bots.Add(player);
        world.PlaceAt(player, 10, 0, BotPhase.Racing);
        player.Speed = 30;
        var laps = new List<RecordedLap>();
        var cur = new List<RecordedSample>();
        double lapStart = 0;
        int lastLaps = 0;
        double t = 0;
        world.Advance(0);
        while (laps.Count < 3 && t < 600)
        {
            t += 0.05;
            world.Advance(t);
            var pose = world.GetPose(player);
            // the "player" drives 1.5 m right of the racing line (shifted when recording)
            var lat = line.LateralAt(line.WrapS((float)player.Distance));
            cur.Add(new RecordedSample(pose.Position + lat * 1.5f, player.Speed, player.Throttle, player.Brake));
            if (player.LapsCompleted != lastLaps)
            {
                if (lastLaps > 0) laps.Add(new RecordedLap { LapTime = (float)(t - lapStart), Valid = true, Samples = cur });
                cur = new List<RecordedSample>();
                lastLaps = player.LapsCompleted;
                lapStart = t;
            }
        }
        var profile = CloneProfile.Build(line, laps, "1", "Player", "generic");
        Check($"clone profile from {laps.Count} laps", profile != null && profile.LapsUsed == laps.Count);
        if (profile == null) return;
        float avgOffset = profile.Offset.Average();
        Check($"clone profile: line 1.5 m to the side (average offset {avgOffset:F2} m)", MathF.Abs(MathF.Abs(avgOffset) - 1.5f) < 0.4f);

        var w2 = new RaceWorld(line, new RaceWorldSettings { Seed = 22, HumanErrors = false, RaceStartTime = -100 });
        var clone = new RaceBot { Id = 1, Name = "Clone", Car = new CarSpec(), Driver = new DriverProfile { Pace = 1, Aggression = 0.3f, Consistency = 1 }, Clone = profile };
        w2.Bots.Add(clone);
        w2.PlaceAt(clone, 10, 0, BotPhase.Racing);
        clone.Speed = 30;
        t = 0;
        float offSum = 0; int offN = 0;
        w2.Advance(0);
        while (clone.LapsCompleted < 3 && t < 600)
        {
            t += 0.05;
            w2.Advance(t);
            if (clone.LapsCompleted >= 1) { offSum += clone.Offset; offN++; }
        }
        float playerLap = laps.Average(l => l.LapTime);
        Check($"clone laps like the player ({clone.LastLapSeconds:F1} s vs {playerLap:F1} s)", MathF.Abs(clone.LastLapSeconds - playerLap) < playerLap * 0.04f);
        Check($"clone drives the player's line (average offset {offSum / Math.Max(1, offN):F2} m)", MathF.Abs(offSum / Math.Max(1, offN) - avgOffset) < 0.6f);
    }

    private static void QueueTest(RacingLine line)
    {
        // Two careful drivers side by side all around the lap: one gives way, not both (they used to slow each other down to a standstill).
        int stuck = 0, runs = 0;
        float slowest = float.MaxValue;
        for (float s = 100; s < line.Length - 100; s += 90)
        for (int gap = 0; gap <= 3; gap++)
        {
            runs++;
            var w = Queue(line, 1, true, ("Chill", 96), ("Chill", 90));
            w.PlaceAt(w.Bots[0], s, -1.3f, BotPhase.Racing);
            w.PlaceAt(w.Bots[1], s + gap, 1.3f, BotPhase.Racing);
            foreach (var b in w.Bots) b.Speed = 40;
            float low = float.MaxValue;
            for (double t = 0.05; t < 12; t += 0.05) { w.Advance(t); low = MathF.Min(low, w.Bots.Max(b => b.Speed)); }
            slowest = MathF.Min(slowest, low);
            if (low < 5) stuck++;
        }
        Check($"side by side, {runs} places: {stuck} standstills (slowest {slowest * 3.6f:F0} km/h)", stuck == 0);

        // A full grid with the slowest in front, the worst case for pile-ups
        int hard = 0, driven = 0;
        for (int seed = 1; seed <= 4; seed++)
        {
            var w = Queue(line, seed, false, Enumerable.Range(0, 20).Select(i => (Personality.Defaults()[i % Personality.Defaults().Count].Personality.Name, 76f + i)).ToArray());
            w.Incident += (_, _, kind, _) => hard += kind == "crash" ? 1 : 0; // over 30 km/h
            for (double t = 0.05; t < 240; t += 0.05) w.Advance(t);
            driven += w.Bots.Sum(b => b.LapsCompleted);
        }
        Check($"full grid, slowest in front: {hard} hits over 30 km/h in 4 races, {driven} laps", hard <= 2 && driven > 0);
    }

    private static RaceWorld Queue(RacingLine line, int seed, bool started, params (string Personality, float Strength)[] drivers)
    {
        var w = new RaceWorld(line, new RaceWorldSettings { Seed = seed, RaceStartTime = started ? -100 : 0 });
        for (int i = 0; i < drivers.Length; i++)
        {
            var d = DriverProfile.FromStrength(drivers[i].Strength, 0, 60);
            d.Personality = Personality.BuiltIn(drivers[i].Personality)!;
            d.Pace = 0.9f + 0.001f * drivers[i].Strength;
            var bot = new RaceBot { Id = i, Name = $"Q{i}", Car = QueueCar, Driver = d };
            w.Bots.Add(bot);
            w.PlaceAtGridSlot(bot, i);
        }
        w.StartRace(0);
        w.Advance(0);
        return w;
    }

    private static readonly CarSpec QueueCar = new();

    /// <summary>The bodies lean the right way and within the limits, and the race is the same to the last bit with and without it.</summary>
    private static void BodyTest(RacingLine line)
    {
        (double[] Distances, float Wrong, int Corners, float MaxRoll, float MaxPitch, int Dives, int WrongDives) Race(bool body, CarSpec car)
        {
            var world = new RaceWorld(line, new RaceWorldSettings { Seed = 21, RaceStartTime = 0, Damage = true, DamageRate = 1, BodyMotion = body });
            for (int i = 0; i < 10; i++)
            {
                var d = DriverProfile.FromStrength(78 + i, 0.6f, 80);
                d.Errors = DriverProfile.ErrorsFor(78 + i);
                world.Bots.Add(new RaceBot { Id = i, Name = $"B{i}", Car = car, Driver = d });
            }
            world.PlaceOnGrid(world.Bots);
            world.StartRace(0);
            world.Advance(0);
            int corners = 0, wrong = 0, dives = 0, wrongDives = 0;
            float maxRoll = 0, maxPitch = 0;
            for (double t = 0.05; t < 200; t += 0.05)
            {
                world.Advance(t);
                foreach (var b in world.Bots)
                {
                    maxRoll = MathF.Max(maxRoll, MathF.Abs(b.BodyRoll));
                    maxPitch = MathF.Max(maxPitch, MathF.Abs(b.BodyPitch));
                    if (b.Mistake != MistakeKind.None || b.Speed < 15) continue;
                    // in a steady corner towards +offset the outside is the other side: it goes down, so the +offset side is up
                    float s = line.WrapS((float)b.Distance), k = line.CurvatureAt(s);
                    if (MathF.Abs(k) > 1 / 150f && MathF.Abs(line.CurvatureAt(line.WrapS(s - 0.4f * b.Speed)) - k) < 0.1f * MathF.Abs(k))
                    {
                        corners++;
                        if (b.BodyRoll * k <= 0) wrong++;
                    }
                    if (b.Accel < -9)
                    {
                        dives++;
                        if (b.BodyPitch >= 0) wrongDives++;
                    }
                }
            }
            return (world.Bots.Select(b => b.Distance).ToArray(), wrong / MathF.Max(1, corners), corners, maxRoll, maxPitch, dives, wrongDives);
        }

        const float deg = 180 / MathF.PI;
        var gt3 = new CarSpec();
        var road = new CarSpec { Springs = BodySprings.From(1400, 2.6f, 0.55f, 1.5f, 1.5f, 0.52f, 28_000, 30_000, 15_000, 8_000) };
        var on = Race(true, gt3);
        var off = Race(false, gt3);
        var soft = Race(true, road);
        Check($"body: leans out of the corner (wrong way {on.Wrong:P1} of {on.Corners})", on.Corners > 100 && on.Wrong < 0.03f);
        Check($"body: nose down under braking (nose up {on.WrongDives} of {on.Dives})", on.Dives > 100 && on.WrongDives < on.Dives * 0.1f);
        Check($"body: GT3 up to {on.MaxRoll * deg:F1}° roll, {on.MaxPitch * deg:F1}° pitch; road car {soft.MaxRoll * deg:F1}° and {soft.MaxPitch * deg:F1}°",
            on.MaxRoll * deg is > 0.4f and < 2.5f && soft.MaxRoll > 1.8f * on.MaxRoll && soft.MaxRoll <= RaceWorld.MaxBodyRoll && soft.MaxPitch <= RaceWorld.MaxBodyPitch);
        Check("body: switched off, flat", off.MaxRoll == 0 && off.MaxPitch == 0);
        Check("body: the race is exactly the same with and without it", on.Distances.SequenceEqual(off.Distances));
        // data a mod can come with: nothing there, or nonsense
        foreach (var odd in new[] { BodySprings.From(1200, 2.6f, 0.5f, 1.6f, 1.6f, 0.45f, 0, 0, 0, 0), BodySprings.From(0, 0, 0, 0, 0, float.NaN, float.NaN, 1e9f, -5, float.PositiveInfinity) })
            Check($"body: odd car data gives usable springs ({odd.RollPerAccel * 9.81f * deg:F2}° per g)", odd.RollPerAccel is > 0 and < 0.02f && odd.PitchPerAccel is > 0 and < 0.02f
                && odd.RollRate is >= 6 and <= 20 && odd.PitchRate is >= 6 and <= 20);
    }

    /// <summary>The weight goes the right way, slides come where the tyres run out, and nothing is left of it when it is switched off.</summary>
    private static void WeightTest(RacingLine line)
    {
        const float deg = 180 / MathF.PI;
        (float Yaw, int InCorner, int NoseIn, int Braking, int Forward, int Slides, int Power, int Laps, bool Finite) Race(bool weight, CarSpec car)
        {
            var world = new RaceWorld(line, new RaceWorldSettings { Seed = 33, RaceStartTime = -100, WeightAndTyres = weight });
            for (int i = 0; i < 10; i++)
            {
                var d = DriverProfile.FromStrength(77 + i, 0.5f, 80);
                d.Errors = DriverProfile.ErrorsFor(77);
                world.Bots.Add(new RaceBot { Id = i, Name = $"W{i}", Car = car, Driver = d });
            }
            world.PlaceOnGrid(world.Bots);
            world.StartRace(0);
            world.Advance(0);
            float yaw = 0;
            int corner = 0, noseIn = 0, braking = 0, forward = 0;
            bool finite = true;
            for (double t = 0.05; t < 300; t += 0.05)
            {
                world.Advance(t);
                foreach (var b in world.Bots)
                {
                    finite &= float.IsFinite(b.SlipYaw + b.RearUse + b.FrontUse + b.WeightShift + b.Speed) && float.IsFinite(world.GetPose(b).Rotation.X);
                    yaw = MathF.Max(yaw, MathF.Abs(b.SlipYaw));
                    float k = line.CurvatureAt(line.WrapS((float)b.Distance));
                    if (b.Speed * b.Speed * MathF.Abs(k) > 10 && MathF.Abs(k) < 1 / 60f) { corner++; if (b.SlipYaw * k > 0) noseIn++; }
                    if (b.Accel < -9) { braking++; if (b.WeightShift < 0) forward++; }
                }
            }
            return (yaw, corner, noseIn, braking, forward, world.Bots.Sum(b => b.SlideCount), world.Bots.Sum(b => b.PowerSlides), world.Bots.Sum(b => b.LapsCompleted), finite);
        }

        var gt3 = Race(true, new CarSpec());
        var strong = Race(true, new CarSpec { Model = "strong", Acceleration = 11, LateralGrip = 1.25f, BrakeGrip = 1.2f, Downforce = 0.0003f, CgHeight = 0.52f });
        var off = Race(false, new CarSpec());
        Check($"weight: goes to the front on the brakes ({gt3.Forward} of {gt3.Braking})", gt3.Braking > 100 && gt3.Forward > 0.95f * gt3.Braking);
        Check($"tyres: fast corners with the nose a little inwards ({gt3.NoseIn} of {gt3.InCorner}), at most {gt3.Yaw * deg:F1}°",
            gt3.InCorner > 100 && gt3.NoseIn > 0.9f * gt3.InCorner && gt3.Yaw * deg is > 0.7f and < 5.5f);
        Check($"tyres: a strong car with little grip slides more on the throttle ({strong.Power}) than a GT3 ({gt3.Power})", strong.Power > gt3.Power && strong.Power > 3);
        Check($"weight: everybody keeps racing ({gt3.Laps} and {strong.Laps} laps, {off.Laps} without)", gt3.Finite && strong.Finite && gt3.Laps >= 0.93f * off.Laps && strong.Laps > 40);
        Check("weight: switched off, nothing left of it", off.Yaw == 0 && off.Power == 0 && off.Forward == 0);
    }

    private static void HumanTest(RacingLine line)
    {
        var world = new RaceWorld(line, new RaceWorldSettings { Seed = 9, RaceStartTime = -100, Damage = true, DamageRate = 1 });
        for (int i = 0; i < 6; i++)
        {
            var d = DriverProfile.FromStrength(76, 0.6f, 80);
            d.Errors = DriverProfile.ErrorsFor(76);
            world.Bots.Add(new RaceBot { Id = i, Name = $"H{i}", Car = new CarSpec(), Driver = d });
        }
        world.PlaceOnGrid(world.Bots);
        world.StartRace(0);
        double t = 0;
        world.Advance(0);
        bool finite = true, sawYaw = false, sawLock = false;
        float maxBeyond = 0;
        while (t < 400)
        {
            t += 0.05;
            world.Advance(t);
            foreach (var b in world.Bots)
            {
                var p = world.GetPose(b);
                finite &= float.IsFinite(p.Position.X) && float.IsFinite(p.Rotation.X) && float.IsFinite(p.Velocity.X);
                sawYaw |= MathF.Abs(b.Yaw) > 0.1f;
                sawLock |= p.FrontTyreFactor == 0;
                int i = line.IndexAt(line.WrapS((float)b.Distance));
                float half = b.Car.Width / 2;
                maxBeyond = MathF.Max(maxBeyond, MathF.Max(b.Offset - (line.RoomPlus[i] - half), -line.RoomMinus[i] + half - b.Offset));
            }
        }
        int mistakes = world.Bots.Sum(b => b.MistakeCount);
        Check($"human errors: {mistakes} mistakes, {world.Bots.Sum(b => b.SpinCount)} spins, {world.Bots.Sum(b => b.ContactCount)} contacts, slides {sawYaw}, lock-ups {sawLock}",
            mistakes > 5 && sawYaw && finite);
        // the widest there is on purpose: an attacker who dived in far too late (RollBrakingMistake, up to 3.5 m and 0.5 m on top)
        Check($"grass: at most {maxBeyond:F2} m beyond the edge", maxBeyond <= 4.05f);
        Check("everybody keeps racing", world.Bots.All(b => b.LapsCompleted >= 5));

        // damage and repair
        var bot = world.Bots[0];
        float grip = bot.CarGrip;
        world.AddDamage(bot, 0, 60);
        Check($"damage slows the car (grip {grip:F3} -> {bot.CarGrip:F3}, repair {RaceWorld.RepairTime(bot):F0} s)", bot.CarGrip < grip && RaceWorld.RepairTime(bot) > 5);
        world.RepairDamage(bot);
        Check("repair", !RaceWorld.HasDamage(bot));

        // signal test phases
        world.StartSignalTest(1000);
        var phases = new[] { 1001.0, 1008, 1014, 1021, 1027, 1035, 1040 }.Select(x => world.SignalTestPhase(x)).ToArray();
        Check($"signal test phases [{string.Join(",", phases)}]", phases.SequenceEqual(new[] { 1, 2, 3, 4, 5, 6, 0 }));
        world.Advance(1001);
        var pose = world.GetPose(world.Bots[1]);
        Check("signal test: left indicator", pose.Indicator == -1);

        // high beams: only with nobody ahead
        var hb = new RaceWorld(line, new RaceWorldSettings { Seed = 2, HumanErrors = false });
        var lead = new RaceBot { Id = 0, Name = "Lead", Car = new CarSpec(), Driver = DriverProfile.FromLevel(95, 0) };
        var follow = new RaceBot { Id = 1, Name = "Follow", Car = new CarSpec(), Driver = DriverProfile.FromLevel(95, 0) };
        hb.Bots.Add(lead);
        hb.Bots.Add(follow);
        hb.PlaceOnGrid(hb.Bots);
        hb.StartRace(0);
        hb.Advance(0);
        for (double x = 0.05; x < 8; x += 0.05) hb.Advance(x);
        // the start is random now (reaction, wheelspin): whoever is in front
        var first = lead.Distance >= follow.Distance ? lead : follow;
        var second = first == lead ? follow : lead;
        Check($"high beams: leader on ({hb.GetPose(first).HighBeam}), car right behind dipped ({hb.GetPose(second).HighBeam})",
            hb.GetPose(first).HighBeam && !hb.GetPose(second).HighBeam);
    }

    private static void StuckTest(RacingLine line)
    {
        // a jam: three bots side by side and one behind, all standing, a stopped player car right in front of them
        var world = new RaceWorld(line, new RaceWorldSettings { Seed = 8, HumanErrors = false, RaceStartTime = -100 });
        var start = new List<RaceBot>();
        for (int i = 0; i < 4; i++)
        {
            var b = new RaceBot { Id = i, Name = $"J{i}", Car = new CarSpec(), Driver = DriverProfile.FromLevel(95, 60) };
            world.Bots.Add(b);
        }
        world.PlaceAt(world.Bots[0], 300, -2.3f, BotPhase.Racing);
        world.PlaceAt(world.Bots[1], 300, 0f, BotPhase.Racing);
        world.PlaceAt(world.Bots[2], 300.5, 2.3f, BotPhase.Racing);
        world.PlaceAt(world.Bots[3], 294, 0f, BotPhase.Racing);
        foreach (var b in world.Bots) { b.Speed = 0; b.TimingValid = true; }
        var wreck = world.GetOrAddExternal(99);
        var wreckPos = line.PositionAt(306, 0.3f);
        var yellows = new List<YellowFlagEvent>();
        world.YellowFlag += e => yellows.Add(e);
        double t = 0;
        world.Advance(0);
        while (t < 90)
        {
            t += 0.05;
            world.UpdateExternal(wreck, wreckPos, System.Numerics.Vector3.Zero);
            world.Advance(t);
        }
        float minMoved = world.Bots.Min(b => (float)b.Distance - 300);
        Check($"stuck cluster sorted out: every bot got going (min {minMoved:F0} m, ghosts {world.Bots.Sum(b => b.GhostCount)})", minMoved > 150);
        Check($"yellow flag for the stopped car ({yellows.Count} messages)", yellows.Any(y => y.CarId == 99));

        // road completely blocked by standing player cars: after GhostAfter the bot ghosts through
        var w2 = new RaceWorld(line, new RaceWorldSettings { Seed = 9, HumanErrors = false, RaceStartTime = -100 });
        var g = new RaceBot { Id = 0, Name = "G", Car = new CarSpec(), Driver = DriverProfile.FromLevel(95, 60) };
        w2.Bots.Add(g);
        w2.PlaceAt(g, 300, 0, BotPhase.Racing);
        g.TimingValid = true;
        int idx = line.IndexAt(310);
        var blockers = new List<(ExternalCar Car, System.Numerics.Vector3 Pos)>();
        for (float off = -line.RoomMinus[idx]; off <= line.RoomPlus[idx]; off += 1.9f)
            blockers.Add((w2.GetOrAddExternal(100 + blockers.Count), line.PositionAt(310, off)));
        t = 0;
        w2.Advance(0);
        double ghostAt = -1;
        while (t < 80)
        {
            t += 0.05;
            foreach (var (car, pos) in blockers) w2.UpdateExternal(car, pos, System.Numerics.Vector3.Zero);
            w2.Advance(t);
            if (ghostAt < 0 && g.GhostUntil > t) ghostAt = t;
        }
        Check($"road blocked: ghosted after {ghostAt:F0} s and got through ({g.Distance - 300:F0} m)", ghostAt > 20 && g.Distance > 400);
    }

    /// <summary>Compound choice: road cars on their semislicks, slick cars by stint and driver, qualifying soft, LEGAL_TYRES, no rain tyres.</summary>
    private static void TyreTest(RacingLine line)
    {
        Lut Wear(float drop20) => new([0, 20, 60], [100, 100 * (1 - drop20), 100 * (1 - drop20 * 2)]);
        var street = new CarSpec { Model = "street" };
        street.Compounds = [new Compound { Index = 0, Name = "Street", ShortName = "ST", Grip = 0.965f, Wear = Wear(0.04f) },
            new Compound { Index = 1, Name = "Semislicks", ShortName = "SM", Grip = 1, Wear = Wear(0.14f) },
            new Compound { Index = 2, Name = "Wet", ShortName = "W", Grip = 0.9f }];
        street.DefaultCompound = street.Compounds[1];
        var gt3 = new CarSpec { Model = "gt3", CalibratedTyreVkmPerLap = 2 };
        gt3.Compounds = [new Compound { Index = 0, Name = "Slick Soft", ShortName = "S", Grip = 1.013f, Wear = Wear(0.10f) },
            new Compound { Index = 1, Name = "Slick Medium", ShortName = "M", Grip = 1, Wear = Wear(0.04f) },
            new Compound { Index = 2, Name = "Slick Hard", ShortName = "H", Grip = 0.987f, Wear = Wear(0.025f) },
            new Compound { Index = 3, Name = "Wet", ShortName = "W", Grip = 0.95f }];
        gt3.DefaultCompound = gt3.Compounds[1];
        var world = new RaceWorld(line, new RaceWorldSettings { Seed = 2, TyreWearRate = 1 });
        var builtIn = Personality.Defaults().ToDictionary(p => p.Personality.Name, p => p.Personality);
        RaceBot Bot(CarSpec car, string personality, float aggression, string legal = "")
        {
            var b = new RaceBot { Id = 0, Name = personality, Car = car, Driver = DriverProfile.FromLevel(95, 50), LegalTyres = legal };
            b.Driver.Personality = builtIn[personality];
            b.Driver.Aggression = aggression;
            return b;
        }
        var s = Bot(street, "Balanced", 0.5f);
        world.ChooseTyres(s, 20);
        Check($"road car on its semislicks ({RaceWorld.CompoundName(s)})", RaceWorld.CompoundName(s) == "SM");
        var dive = Bot(gt3, "DiveBomber", 0.8f);
        world.ChooseTyres(dive, 3);
        Check($"short stint, attacker: soft ({RaceWorld.CompoundName(dive)})", RaceWorld.CompoundName(dive) == "S");
        var chill = Bot(gt3, "Chill", 0.3f);
        world.ChooseTyres(chill, 30);
        Check($"long stint, careful driver: hard ({RaceWorld.CompoundName(chill)})", RaceWorld.CompoundName(chill) == "H");
        var legal = Bot(gt3, "DiveBomber", 0.8f, "M;H");
        world.ChooseTyres(legal, 3);
        Check($"LEGAL_TYRES M;H: no soft ({RaceWorld.CompoundName(legal)})", RaceWorld.CompoundName(legal) is "M" or "H");
        var wetOnly = Bot(gt3, "Balanced", 0.5f, "W");
        world.ChooseTyres(wetOnly, 10);
        Check("never rain tyres", wetOnly.Tyres == null);
        world.Settings.Qualifying = true;
        world.ChooseTyres(chill, 30);
        Check($"qualifying: softest ({RaceWorld.CompoundName(chill)})", RaceWorld.CompoundName(chill) == "S");
        world.Settings.Qualifying = false;
        chill.Tyres = gt3.Compounds[0];
        dive.Tyres = gt3.Compounds[2];
        Check("soft wears faster than hard", RaceWorld.WearGrip(chill, 20) < RaceWorld.WearGrip(dive, 20));
    }

    /// <summary>Damage stops by places, shaken drivers, grudges, dirty air.</summary>
    private static void RacecraftTest(RacingLine line)
    {
        var world = new RaceWorld(line, new RaceWorldSettings { Seed = 4, Damage = true, DamageRate = 1, FuelRate = 0 }) { PitLane = TestLane(line) };
        for (int i = 0; i < 6; i++)
        {
            var b = new RaceBot { Id = i, Name = $"D{i}", Car = new CarSpec(), Driver = DriverProfile.FromLevel(95, 50) };
            world.Bots.Add(b);
            world.SetPitBox(b, new Vector3(250 + i * 10, 0, 13));
        }
        world.PlaceOnGrid(world.Bots);
        world.StartRace(0);
        world.Advance(0);
        world.Advance(30); // the field moving, close together
        var lead = world.Bots.OrderByDescending(b => b.Distance).First();
        foreach (var b in world.Bots) { b.RemainingLaps = 20; b.LastLapSeconds = 40; }
        world.AddDamage(lead, 0, 45);
        world.Decide(lead);
        Check($"dented nose in a bunched field: holds the position ({RaceWorld.BodyDamagePercent(lead):F0} %, pit {lead.Pit})", lead.Pit == PitPhase.None);
        lead.Suspension = 0.4f;
        world.Decide(lead);
        Check($"bent suspension: comes in ({lead.Pit})", lead.Pit == PitPhase.Requested);

        var shaken = world.Bots.First(b => b != lead);
        var player = world.GetOrAddExternal(77);
        world.UpdateExternal(player, line.PositionAt(Line(shaken) - 6, shaken.Offset), Vector3.UnitX * 30, true, 30);
        world.OnContact(shaken, line.PositionAt(Line(shaken) - 4, shaken.Offset), 13f, player);
        Check($"shaken after a 47 km/h hit: cautious for {shaken.CautiousUntil - 30:F0} s", shaken.CautiousUntil - 30 > 8);
        Check("remembers who hit him", shaken.GrudgeId == 77);

        var dirty = new RaceBot { Id = 50, Name = "A", Car = new CarSpec(), Driver = DriverProfile.FromLevel(95, 50), Speed = 60 };
        dirty.DirtyAir = 1;
        Check($"dirty air costs grip in a fast corner ({RaceWorld.DirtyAirGrip(dirty):F3})", RaceWorld.DirtyAirGrip(dirty) is < 0.97f and > 0.85f);
        float Line(RaceBot b) => line.WrapS((float)b.Distance);
    }

    /// <param name="tail">Metres the recorded pit lane goes on along the racing line after it is back on it (in most tracks it does).</param>
    private static PitLane TestLane(RacingLine line, float tail = 0)
    {
        var lanePts = new List<FastLanePoint>();
        for (float x = -150; x <= 750; x += 1.5f)
        {
            // joins the line before and after, 9 m to the side along the straight
            float side = x < 50 ? MathF.Max(0, (x + 150) / 200) : x > 550 ? MathF.Max(0, (750 - x) / 200) : 1;
            float z = 9 * side;
            lanePts.Add(new FastLanePoint { Position = new Vector3(x < 0 ? 0 : x, 0, z), Normal = Vector3.UnitY });
        }
        // before x=0 the lane runs on the last metres of the oval: use the line itself there
        for (int i = 0; i < lanePts.Count; i++)
        {
            var p = lanePts[i];
            if (p.Position.X <= 0)
            {
                float back = -(-150 + i * 1.5f);
                var q = line.PositionAt(line.Length - back, 0);
                lanePts[i] = new FastLanePoint { Position = q + new Vector3(0, 0, 9 * MathF.Max(0, (150 - back) / 200)), Normal = Vector3.UnitY };
            }
        }
        for (float d = 1.5f; d <= tail; d += 1.5f)
            lanePts.Add(new FastLanePoint { Position = line.PositionAt(750 + d, 0), Normal = Vector3.UnitY });
        return new PitLane(lanePts.ToArray(), line);
    }

    /// <summary>
    /// Practice and qualifying start from the boxes: a bot on its way out has to see the players in the pit lane and on the track,
    /// in front of it and beside it.
    /// </summary>
    private static void PlayerInPitsTest(RacingLine line)
    {
        var lane = TestLane(line, 500);
        // the player's position over time; returns how long bot and player were inside each other, and how far the bot got
        (float Overlap, float Went, float Closest) Out(int bots, Func<double, float, (Vector3 Pos, Vector3 Vel)> player, double seconds)
        {
            var world = new RaceWorld(line, new RaceWorldSettings { Seed = 7, HumanErrors = false }) { PitLane = lane };
            for (int i = 0; i < bots; i++)
            {
                var bot = new RaceBot { Id = i, Name = $"O{i}", Car = new CarSpec(), Driver = DriverProfile.FromLevel(95, 60), RemainingLaps = int.MaxValue };
                world.Bots.Add(bot);
                world.SetPitBox(bot, new Vector3(250 - i * 30, 0, 13));
                world.ResetCarCondition(bot, 30);
            }
            world.Advance(0);
            foreach (var b in world.Bots) world.ReleaseFromPitBox(b);
            var ext = world.GetOrAddExternal(77);
            double start = world.Bots[0].Distance;
            float overlap = 0, closest = float.MaxValue;
            for (double t = 0.05; t < seconds; t += 0.05)
            {
                var (pos, vel) = player(t, world.Bots[0].PitS);
                world.UpdateExternal(ext, pos, vel, true, t);
                world.Advance(t);
                foreach (var b in world.Bots)
                {
                    var pose = world.GetPose(b);
                    var fwd = Vector3.Normalize(vel.LengthSquared() > 1 ? vel : line.Forward[line.Project(pos).Index]);
                    var d = pose.Position - pos;
                    float along = MathF.Abs(Vector3.Dot(d, fwd)), across = MathF.Abs(Vector3.Dot(d, Vector3.Cross(fwd, Vector3.UnitY)));
                    if (along < 4.4f && across < 1.8f) overlap += 0.05f;
                    if (across < 1.8f) closest = MathF.Min(closest, along - 4.6f);
                }
            }
            return (overlap, (float)(world.Bots[0].Distance - start), closest);
        }
        (Vector3, Vector3) InLane(float s, float v, float off = 0) => (lane.PositionAt(s, off), lane.ForwardAt(s) * v);
        (Vector3, Vector3) OnTrack(float s, float v, float off = 0) => (line.PositionAt(s, off), line.ForwardAt(s) * v);

        var slow = Out(2, (t, _) => InLane(430 + 10 * (float)t, 10), 30);
        Check($"pits: bots stay behind a player at 36 km/h in the pit lane (inside him {slow.Overlap:F1} s, closest {slow.Closest:F1} m)", slow.Overlap == 0 && slow.Went > 150);
        var stopped = Out(1, (t, _) => t < 15 ? InLane(500, 0) : InLane(500 + 15 * (float)(t - 15), 15), 30);
        Check($"pits: a bot waits behind a player who stops in the pit lane (inside him {stopped.Overlap:F1} s), then goes on ({stopped.Went:F0} m)", stopped.Overlap == 0 && stopped.Went > 200);
        var boxed = Out(1, (_, _) => InLane(500, 0, 4), 20);
        Check($"pits: a player standing in the box doesn't hold anybody up ({boxed.Went:F0} m)", boxed.Overlap == 0 && boxed.Went > 350);
        // when a bot with nobody around gets to where the pit lane joins the racing line (700 m)
        double joins = double.NaN;
        Out(1, (t, s) => { if (double.IsNaN(joins) && lane.TrackSAt(s, line) > 700) joins = t; return OnTrack(1500, 0, 20); }, 40);
        var ahead = Out(2, (t, _) => OnTrack(730 + 14 * (float)(t - joins), 14), 40);
        Check($"pit exit: bots don't drive into a slow player on the track (inside him {ahead.Overlap:F1} s, closest {ahead.Closest:F1} m)", ahead.Overlap == 0 && ahead.Went > 400);
        // side by side: a player on the track level with the bot where the pit lane joins the racing line, at several speeds and moments
        float beside = 0; int n = 0;
        foreach (float v in new[] { 20f, 30f, 45f, 60f })
            for (float lead = -30; lead <= 30; lead += 10, n++)
            {
                beside += Out(1, (t, _) => OnTrack(700 + lead + v * (float)(t - joins), v), 45).Overlap;
            }
        Check($"pit exit: no driving into a player who comes past ({beside:F1} s inside him in {n} tries)", beside == 0);
    }

    /// <summary>Carried towards the edge of the road, a car loses its sideways speed over some distance: it doesn't stop dead like against a wall.</summary>
    private static void EdgeTest(RacingLine line)
    {
        float worst = 0, most = float.MinValue;
        int tries = 0;
        for (int i = 0; i < 40; i++)
        {
            float s = line.Length * i / 40, side = i % 2 == 0 ? 1 : -1;
            var world = new RaceWorld(line, new RaceWorldSettings { Seed = 60 + i });
            var bot = new RaceBot { Id = 0, Name = "E", Car = new CarSpec(), Driver = DriverProfile.FromLevel(95, 60), RemainingLaps = int.MaxValue };
            world.Bots.Add(bot);
            float half = bot.Car.Width / 2, room = side > 0 ? line.RoomPlusAt(s) : line.RoomMinusAt(s);
            if (room < half + 1.5f) continue;
            tries++;
            world.PlaceAt(bot, s, side * (room - half - 1.2f), BotPhase.Racing);
            bot.Speed = 25;
            world.Advance(0);
            // runs wide on the way out of a corner, over the edge
            bot.LateralSpeed = side * 2.5f;
            bot.Mistake = MistakeKind.Grass;
            bot.MistakeSide = side;
            bot.MistakeDuration = 3;
            bot.MistakeEnd = 3;
            bot.MistakeTargetOffset = side * (room - half + 3);
            bot.EdgeAllowance = world.Settings.GrassAllowance;
            float was = 2.5f;
            for (double t = 0.01; t < 2.5; t += 0.01)
            {
                world.Advance(t);
                float now = bot.LateralSpeed * side, at = line.WrapS((float)bot.Distance);
                worst = MathF.Max(worst, was - MathF.Max(now, 0));
                was = MathF.Max(now, 0);
                most = MathF.Max(most, side * bot.Offset + half - (side > 0 ? line.RoomPlusAt(at) : line.RoomMinusAt(at)));
            }
        }
        Check($"no invisible wall at the edge: {tries} cars running wide, at most {worst:F2} m/s of sideways speed lost in 10 ms, {most:F2} m beyond the edge", tries >= 20 && worst < 0.5f && most < 1.5f);
    }

    /// <summary>
    /// Practice and qualifying: a player on an out lap or taking it easy, much slower than the bots, on the line or beside it.
    /// They come up on him at full speed: past him or behind him, never into him.
    /// </summary>
    private static void SlowPlayerTest(RacingLine line)
    {
        int runs = 0, hits = 0, passes = 0;
        float worst = 0;
        // his speed round the lap: he brakes for the corners like everybody, only slower (0.35 = an out lap, 0.8 = a beginner)
        var limit = new float[line.Count];
        for (int i = 0; i < limit.Length; i++) limit[i] = MathF.Min(68, MathF.Sqrt(13 / MathF.Max(1e-4f, MathF.Abs(line.Curvature[i]))));
        for (int n = 2 * limit.Length; n > 0; n--)
        {
            int i = n % limit.Length, next = (i + 1) % limit.Length;
            limit[i] = MathF.Min(limit[i], MathF.Sqrt(limit[next] * limit[next] + 2 * 9 * line.Spacing));
        }
        for (int n = 1; n < 2 * limit.Length; n++)
        {
            int i = n % limit.Length, last = (n - 1) % limit.Length;
            limit[i] = MathF.Min(limit[i], MathF.Sqrt(limit[last] * limit[last] + 2 * 5 * line.Spacing));
        }
        foreach (float pace in new[] { 0.35f, 0.5f, 0.65f, 0.8f })
            foreach (float off in new[] { -3f, -1.5f, 0f, 1.5f, 3f })
                for (int k = 0; k < 8; k += 3, runs++)
                {
                    var world = new RaceWorld(line, new RaceWorldSettings { Seed = 20 + k, HumanErrors = false });
                    for (int i = 0; i < 2; i++)
                    {
                        world.Bots.Add(new RaceBot { Id = i, Name = $"F{i}", Car = new CarSpec(), Driver = DriverProfile.FromLevel(94, 30 + 10 * k), RemainingLaps = int.MaxValue });
                        world.Bots[i].Driver.Personality = Personality.Defaults()[(k + i) % 4].Personality; // all kinds of drivers
                        world.PlaceAt(world.Bots[i], 100 - 40 * i, 0, BotPhase.Racing);
                        world.Bots[i].Speed = 40;
                    }
                    world.Advance(0);
                    var ext = world.GetOrAddExternal(77);
                    double s = 250 + line.Length * k / 10;
                    var inside = new double[] { -9, -9 };
                    var from = new double[2];
                    float Rel(int i) => line.Delta(line.WrapS((float)s), line.WrapS((float)world.Bots[i].Distance));
                    var was = new[] { Rel(0), Rel(1) };
                    var sent = new Queue<(double T, Vector3 Pos, Vector3 Vel)>();
                    for (double t = 0.02; t < 60; t += 0.02)
                    {
                        float v = pace * limit[line.IndexAt(line.WrapS((float)s))];
                        s += v * 0.02;
                        int at = line.IndexAt(line.WrapS((float)s));
                        float o = Math.Clamp(off, -line.RoomMinus[at] + 1, line.RoomPlus[at] - 1);
                        // his packets need 40 ms
                        sent.Enqueue((t, line.PositionAt((float)s, o), line.Forward[at] * v));
                        if (sent.Peek().T <= t - 0.04) { var m = sent.Dequeue(); world.UpdateExternal(ext, m.Pos, m.Vel, true, m.T); }
                        var before = world.Bots.Select(b => b.Speed).ToArray();
                        world.Advance(t);
                        for (int i = 0; i < 2; i++)
                        {
                            float ds = Rel(i);
                            if (was[i] < 0 && ds >= 0 && ds < 20) passes++;
                            was[i] = ds;
                            if (MathF.Abs(ds) > 4.4f || MathF.Abs(world.Bots[i].Offset - o) > 1.8f) continue;
                            if (t - inside[i] > 1) { hits++; worst = MathF.Max(worst, (before[i] - v) * 3.6f); }
                            inside[i] = t;
                        }
                    }
                }
        float inner = line.RoomPlusAt(Straight + 120) < line.RoomMinusAt(Straight + 120) ? 1 : -1;
        // coming up beside him where the road gets narrow for two (the inside of the corner): out of it behind him, not through his tail
        float into = 0;
        int starts = 0;
        for (int k = 0; k < 60; k++, starts++)
        {
            float v = 18 + 3 * (k % 4), back = 8 + 5 * (k / 4 % 5);
            var world = new RaceWorld(line, new RaceWorldSettings { Seed = 40 + k, HumanErrors = false });
            var bot = new RaceBot { Id = 0, Name = "S", Car = new CarSpec(), Driver = DriverProfile.FromLevel(94, 80), RemainingLaps = int.MaxValue };
            world.Bots.Add(bot);
            double s = Straight - 40 + 40 * (k / 20);
            world.PlaceAt(bot, s - back, 2.6f * inner, BotPhase.Racing);
            bot.Speed = v + 8;
            world.Advance(0);
            var ext = world.GetOrAddExternal(77);
            for (double t = 0.02; t < 10; t += 0.02)
            {
                s += v * 0.02;
                world.UpdateExternal(ext, line.PositionAt((float)s, 0), line.ForwardAt((float)s) * v, true, t);
                world.Advance(t);
                float ds = line.Delta(line.WrapS((float)bot.Distance), line.WrapS((float)s));
                if (MathF.Abs(ds) < 4.2f && MathF.Abs(bot.Offset) < 1.6f) into += 0.02f;
            }
        }
        Check($"a road too narrow for two: the bot backs out behind the player ({into:F1} s inside him in {starts} tries)", into < 0.4f);
        Check($"slow player: two bots come past him ({passes} passes in {runs} runs), {hits} contacts, hardest {worst:F0} km/h", hits <= 1 && passes > runs);
    }

    /// <summary>The touches of recorded races, 100 variations of each: a bot looks ahead for the player beside or in front of it.</summary>
    private static void BesidePlayerTest(RacingLine line)
    {
        // at most this many touches in 100 (before: 4, 35, 1 and 7)
        int[] most = [2, 3, 1, 1];
        for (int k = 0; k < CloseRacing.Meetings.Length; k++)
        {
            var (touched, hard, _) = CloseRacing.MeetAll(line, k, 100);
            Check($"a player beside or ahead, {CloseRacing.Meetings[k]}: {touched} of 100 touched, {hard} hard", touched <= most[k]);
        }
        // a player who stands on the road (or crawls along) must not hold everybody up for good
        int past = 0, cars = 0;
        foreach (float at in new[] { 300f, Straight + 60, Straight + 125 })
            foreach (float off in new[] { -2f, 0f, 2f })
                foreach (float v in new[] { 0f, 3f })
                {
                    var world = new RaceWorld(line, new RaceWorldSettings { Seed = 3, HumanErrors = false, PlayerSideMargin = 1, SideMargin = 0.8f, PlayerOverlap = 5 });
                    for (int i = 0; i < 3; i++, cars++)
                    {
                        world.Bots.Add(new RaceBot { Id = i, Name = $"P{i}", Car = new CarSpec(), Driver = DriverProfile.FromLevel(88, 10), RemainingLaps = int.MaxValue });
                        world.Bots[i].Driver.Personality = Personality.Defaults()[i].Personality;
                        world.PlaceAt(world.Bots[i], at - 130 - 25 * i, 0, BotPhase.Racing);
                        world.Bots[i].Speed = 25;
                    }
                    world.Advance(0);
                    var ext = world.GetOrAddExternal(77);
                    float s = at;
                    for (double t = 0.02; t < 60; t += 0.02)
                    {
                        s += v * 0.02f;
                        world.UpdateExternal(ext, line.PositionAt(s, off), line.ForwardAt(s) * v, true, t);
                        world.Advance(t);
                    }
                    past += world.Bots.Count(b => b.Distance > s + 20);
                }
        Check($"a player who stands or crawls on the road: {past} of {cars} bots get round him in a minute (30 before they looked ahead for players)", past >= 28);
    }

    /// <summary>Who drives past close to the pit lane isn't in the pits (his lap would count as one through the pits), who drives in it is.</summary>
    private static void PassingThePitsTest(RacingLine line)
    {
        var lane = TestLane(line, 500);
        var world = new RaceWorld(line, new RaceWorldSettings { Seed = 6 }) { PitLane = lane };
        var ext = world.GetOrAddExternal(88);
        int wrong = 0, seen = 0, back = 0;
        double t = 0;
        for (float x = lane.LimiterStart + 1; x < lane.LimiterEnd; x += 2)
        {
            float s = lane.TrackSAt(x, line), off = lane.TrackOffset[lane.IndexAt(x)];
            var fwd = line.ForwardAt(s);
            // past it at racing speed, as close as the road lets him
            world.UpdateExternal(ext, line.PositionAt(s, Math.Clamp(off, -line.RoomMinusAt(s) + 1, line.RoomPlusAt(s) - 1)), fwd * 70, true, t += 1);
            if (world.ExternalInPitLane(88)) wrong++;
            // in the lane, with the limiter on
            world.UpdateExternal(ext, lane.Position[lane.IndexAt(x)], lane.Forward[lane.IndexAt(x)] * 20, true, t += 1);
            if (x > lane.RejoinS + 1) { if (world.ExternalInPitLane(88)) back++; }
            else if (world.ExternalInPitLane(88)) seen++;
            else wrong++;
        }
        Check($"past the pit lane: nobody on the road counts as in the pits ({wrong} wrong, {back} after the exit), {seen} times in the lane", wrong == 0 && back <= 1 && seen > 100);
    }

    private static void PitTest(RacingLine line)
    {
        var lane = TestLane(line);
        var world = new RaceWorld(line, new RaceWorldSettings { Seed = 5, FuelRate = 6, TyreWearRate = 1 }) { PitLane = lane };
        int stops = 0;
        world.PitStopCompleted += (_, _, _, _) => stops++;
        for (int i = 0; i < 4; i++)
        {
            var bot = new RaceBot { Id = i, Name = $"P{i}", Car = new CarSpec { FuelCapacity = 60, KmPerLiter = 1.6f }, Driver = DriverProfile.FromLevel(95, 50) };
            world.Bots.Add(bot);
            world.SetPitBox(bot, new Vector3(250 + i * 10, 0, 13));
        }
        world.PlaceOnGrid(world.Bots);
        foreach (var b in world.Bots) world.ResetCarCondition(b, world.FuelForLaps(b, 3));
        world.StartRace(0);
        double t = 0;
        world.Advance(0);
        bool dry = false;
        while (t < 1500 && world.Bots.Any(b => b.LapsCompleted < 12))
        {
            t += 0.05;
            foreach (var b in world.Bots) b.RemainingLaps = Math.Max(0, 12 - b.LapsCompleted);
            world.Advance(t);
            dry |= world.Bots.Any(b => b.Fuel <= 0 && b.LapsCompleted < 12);
        }
        Check($"pit lane {lane.Length:F0} m, limiter {lane.LimiterStart:F0}-{lane.LimiterEnd:F0}", lane.LimiterEnd > lane.LimiterStart);
        Check($"pit stops made ({stops}), all finished", stops >= 4 && world.Bots.All(b => b.LapsCompleted >= 12));
        Check("nobody ran out of fuel", !dry);

        // rain: less grip, more careful
        var rain = new RaceWorld(line, new RaceWorldSettings { Seed = 6, Wetness = 0.8f, Water = 0.3f, RainIntensity = 0.5f });
        var rb = new RaceBot { Id = 0, Name = "R", Car = new CarSpec(), Driver = DriverProfile.FromLevel(95, 50) };
        rain.Bots.Add(rb);
        Check($"rain: wet grip {rain.RainGrip(rb):F2}", rain.RainGrip(rb) < 0.9f);
    }

    private static void Check(string name, bool ok)
    {
        Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {name}");
        if (!ok) _failed++;
    }

    private const float Straight = 600, Radius = 80;
    private static float ExpectedLength => 2 * Straight + 2 * MathF.PI * Radius;

    /// <summary>Oval: two 600 m straights, two left-hand 180° corners with R=80 m, 12 m wide. The line hugs the inside in the corners.</summary>
    internal static FastLanePoint[] SyntheticTrack()
    {
        var pts = new List<FastLanePoint>();
        void Add(Vector3 pos, Vector3 fwd, float insideRoom)
        {
            // driving direction with Y up; "left" of the car = cross(up, fwd)
            pts.Add(new FastLanePoint
            {
                Position = pos, Forward = fwd, Normal = Vector3.UnitY,
                SideLeft = insideRoom, SideRight = 12 - insideRoom, Speed = 30
            });
        }

        for (float s = 0; s < Straight; s += 1.5f)
            Add(new Vector3(s, 0, 0), Vector3.UnitX, 6);
        for (float a = 0; a < MathF.PI; a += 1.5f / Radius)
        {
            var c = new Vector3(Straight, 0, -Radius);
            var pos = c + new Vector3(MathF.Sin(a), 0, MathF.Cos(a)) * Radius;
            Add(pos, new Vector3(MathF.Cos(a), 0, -MathF.Sin(a)), 1.2f + 4.8f * MathF.Abs(a / MathF.PI - 0.5f) * 2);
        }
        for (float s = 0; s < Straight; s += 1.5f)
            Add(new Vector3(Straight - s, 0, -2 * Radius), -Vector3.UnitX, 6);
        for (float a = 0; a < MathF.PI; a += 1.5f / Radius)
        {
            var c = new Vector3(0, 0, -Radius);
            var pos = c + new Vector3(-MathF.Sin(a), 0, -MathF.Cos(a)) * Radius;
            Add(pos, new Vector3(-MathF.Cos(a), 0, MathF.Sin(a)), 1.2f + 4.8f * MathF.Abs(a / MathF.PI - 0.5f) * 2);
        }
        return pts.ToArray();
    }
}
