using TrackGeometry;
using System.Numerics;
using BotDriverPlugin.Core;

namespace BotDriverTool;

/// <summary>
/// A person in the middle of the bots: uneven pace, brakes early or hard, wanders across the road, and does not dodge a car beside or
/// behind him (he can't see it). Every touch is counted with how it came about, so changes to the bots' attention can be measured.
/// </summary>
public sealed class CloseRacing
{
    public int Races, Rear, Side, HardSide, HardRear;
    public float WorstRear, WorstSide, Seconds, Close;
    public int Passes, Lost;
    /// <summary>The fight with him: attacks begun, moves to cover the inside, seconds side by side with a bot and with a bot attacking.</summary>
    public int Attacks, Defends;
    public float SideBySide, UnderAttack;
    public readonly Dictionary<string, int> Why = new();
    public Action<string>? Log;
    /// <summary>Writes out three seconds of this bot against him.</summary>
    public int WatchBot = -1;
    public double WatchFrom;

    /// <summary>His speed round the lap at the limit: cornering grip, braking and drive as given (m/s²).</summary>
    public static float[] Limit(RacingLine line, float corner, float brake, float drive)
    {
        var limit = new float[line.Count];
        for (int i = 0; i < limit.Length; i++) limit[i] = MathF.Min(68, MathF.Sqrt(corner / MathF.Max(1e-4f, MathF.Abs(line.Curvature[i]))));
        for (int n = 2 * limit.Length; n > 0; n--)
        {
            int i = n % limit.Length, next = (i + 1) % limit.Length;
            limit[i] = MathF.Min(limit[i], MathF.Sqrt(limit[next] * limit[next] + 2 * brake * line.Spacing));
        }
        for (int n = 1; n < 2 * limit.Length; n++)
        {
            int i = n % limit.Length, last = (n - 1) % limit.Length;
            limit[i] = MathF.Min(limit[i], MathF.Sqrt(limit[last] * limit[last] + 2 * drive * line.Spacing));
        }
        return limit;
    }

    public void Race(RacingLine line, int seed, float pace, float seconds, float level = 88, float aggression = 8)
    {
        Races++;
        var rng = new Random(seed);
        var early = Limit(line, 14, 7, 5);
        var late = Limit(line, 14, 13, 5);
        var world = new RaceWorld(line, new RaceWorldSettings { Seed = seed, HumanErrors = false, PlayerSideMargin = 1, SideMargin = 0.8f, PlayerOverlap = 5, BotContacts = false, IsRace = true });
        var kinds = Personality.Defaults();
        for (int i = 0; i < 9; i++)
        {
            var bot = new RaceBot { Id = i, Name = $"B{i}", Car = new CarSpec(), Driver = DriverProfile.FromLevel(level - 3 + 6 * rng.NextSingle(), aggression * 2 * rng.NextSingle()), RemainingLaps = int.MaxValue };
            bot.Driver.Personality = kinds[(i + seed) % kinds.Count].Personality;
            world.Bots.Add(bot);
            world.PlaceAt(bot, 1000 - 14 * (i < 4 ? i : i + 1), i % 2 == 0 ? 1.5f : -1.5f, BotPhase.Racing);
            bot.Speed = 35;
        }
        world.Advance(0);
        world.StartRace(-60);
        for (int i = 0; i < 9; i++) world.Bots[i].Speed = 35;
        var me = world.GetOrAddExternal(77);
        double s = 1000 - 14 * 4;
        float v = 35, off = 0, lat = 0, aim = 0, want = pace;
        double nextAim = 3, nextPace = 5, liftUntil = -1, nextLift = 8;
        bool brakesEarly = false;
        var sent = new Queue<(double T, Vector3 Pos, Vector3 Vel)>();
        var last = new double[9];
        Array.Fill(last, -9);
        var was = new float[9];
        var covered = new int[9];
        for (int i = 0; i < 9; i++) was[i] = Rel(i);
        const float dt = 0.02f;
        float Rel(int i) => line.Delta(line.WrapS((float)s), line.WrapS((float)world.Bots[i].Distance));
        for (double t = dt; t < seconds; t += dt)
        {
            if (t > nextAim) { aim = -3 + 6 * rng.NextSingle(); nextAim = t + 2 + 4 * rng.NextDouble(); }
            if (t > nextPace) { want = pace * (0.94f + 0.1f * rng.NextSingle()); brakesEarly = rng.NextDouble() < 0.5; nextPace = t + 4 + 5 * rng.NextDouble(); }
            if (t > nextLift) { liftUntil = t + 0.3 + 0.6 * rng.NextDouble(); nextLift = t + 10 + 15 * rng.NextDouble(); }
            int at = line.IndexAt(line.WrapS((float)s));
            float target = want * (brakesEarly ? early : late)[at];
            if (t < liftUntil) target = MathF.Min(target, v - 1);
            // what he does see: the car in front of him
            for (int i = 0; i < 9; i++)
            {
                float ds = Rel(i);
                if (ds > 3 && ds < 60 && MathF.Abs(world.Bots[i].Offset - off) < 2.3f)
                    target = MathF.Min(target, world.Bots[i].Speed + (ds - 8) * 0.8f);
            }
            float a = Math.Clamp((target - v) / 0.1f, t < liftUntil ? -5 : -12.5f, 5);
            v = MathF.Max(3, v + a * dt);
            float goal = Math.Clamp(aim, -line.RoomMinus[at] + 1.1f, line.RoomPlus[at] - 1.1f);
            lat += Math.Clamp(Math.Clamp((goal - off) * 1.2f, -1.6f, 1.6f) - lat, -4 * dt, 4 * dt);
            off += lat * dt;
            s += v * dt / MathF.Max(0.5f, 1 - line.Curvature[at] * off);
            // his packets need 40 ms
            sent.Enqueue((t, line.PositionAt((float)s, off), line.Forward[at] * v + line.LateralAt((float)s) * lat));
            if (sent.Peek().T <= t - 0.04) { var m = sent.Dequeue(); world.UpdateExternal(me, m.Pos, m.Vel, true, m.T); }
            var speed = new float[9]; var slide = new float[9]; var ot = new int[9];
            for (int i = 0; i < 9; i++) { speed[i] = world.Bots[i].Speed; slide[i] = world.Bots[i].LateralSpeed; ot[i] = world.Bots[i].OvertakeTargetId; }
            world.Advance(t);
            Seconds += dt;
            bool close = false, abreast = false, attacked = false;
            for (int i = 0; i < 9; i++)
            {
                var b = world.Bots[i];
                float ds = Rel(i), side = b.Offset - off;
                if (was[i] < 0 && ds >= 0 && ds < 20) Passes++;
                if (was[i] > 0 && ds <= 0 && ds > -20) Lost++;
                was[i] = ds;
                if (MathF.Abs(ds) < 7) close = true;
                if (MathF.Abs(ds) < 4.6f && MathF.Abs(side) < 5) abreast = true;
                if (b.OvertakeTargetId == 77) { attacked = true; if (ot[i] != 77) Attacks++; }
                if (b.Defends > covered[i] && ds > 0 && ds < 25) Defends++;
                covered[i] = b.Defends;
                if (MathF.Abs(ds) > (b.Car.Length + me.Length) / 2 || MathF.Abs(side) > (b.Car.Width + me.Width) / 2) continue;
                if (t - last[i] > 1)
                {
                    bool beside = MathF.Abs(side) > 1.5f;
                    float closing = speed[i] - v, together = -(slide[i] - lat) * MathF.Sign(side);
                    if (!beside && ds > 0) { last[i] = t; continue; } // he ran into it himself
                    string why = $"{(beside ? "side" : "rear")} {(ot[i] == 77 ? "attacking him" : "not attacking")}{(beside ? MathF.Abs(lat) < 0.3f || lat * side < 0 ? ", the bot came over" : ", he came over" : "")}";
                    Why[why] = Why.GetValueOrDefault(why) + 1;
                    if (beside) { Side++; if (together > 1.5f || closing > 5) HardSide++; WorstSide = MathF.Max(WorstSide, together); }
                    else { Rear++; if (closing * 3.6f > 8) HardRear++; WorstRear = MathF.Max(WorstRear, closing * 3.6f); }
                    Log?.Invoke($"seed {seed} t={t:F1} {why} bot {i} {b.Driver.Personality.Name} ds={ds:F1} side={side:F2} v={v * 3.6f:F0} closing={closing * 3.6f:F0} km/h bot lat={slide[i]:F1} his lat={lat:F1} a={a:F0}");
                    world.OnContact(b, line.PositionAt((float)s, off), MathF.Max(MathF.Abs(closing), MathF.Abs(together)), me);
                }
                last[i] = t;
            }
            if (WatchBot >= 0 && t > WatchFrom && t < WatchFrom + 3)
            {
                var w = world.Bots[WatchBot];
                Log?.Invoke($"  t={t:F2} s={line.WrapS((float)s):F0} ds={Rel(WatchBot):F1} his {off:F1} ({lat:F1}) {v * 3.6f:F0} bot {w.Offset:F1} -> {w.TargetOffset:F1} ({w.LateralSpeed:F1}) {w.Speed * 3.6f:F0} -> {w.TargetSpeed * 3.6f:F0} ot={w.OvertakeTargetId} mistake={w.Mistake} room {-line.RoomMinusAt((float)w.Distance):F1}..{line.RoomPlusAt((float)w.Distance):F1}");
            }
            if (close) Close += dt;
            if (abreast) SideBySide += dt;
            if (attacked) UnderAttack += dt;
        }
    }

    /// <summary>What happened in one meeting: touched, how hard the bot came in (m/s, forward and sideways), how near (m of air beside him).</summary>
    public readonly record struct Meeting(bool Touched, float Closing, float Sideways, float BotGained);

    public static readonly string[] Meetings = ["inside runs out", "opens his line", "back onto the road", "brakes in front"];

    /// <summary>
    /// One bot and one person, seen in recorded races: the bot is beside him on the inside while the road gets narrow, he runs out to the
    /// outside of the corner with a bot there, he comes back onto the road slowly, he brakes hard with the bot on his bumper.
    /// </summary>
    public static Meeting Meet(RacingLine line, int kind, int seed, Action<string>? log = null)
    {
        var rng = new Random(1000 * kind + seed);
        float R(float a, float b) => a + (b - a) * rng.NextSingle();
        const float straight = 600, corner = 251, dt = 0.02f;
        float inner = line.RoomPlusAt(straight + corner / 2) < line.RoomMinusAt(straight + corner / 2) ? 1 : -1;
        var limit = Limit(line, 13, 11, 5);
        var world = new RaceWorld(line, new RaceWorldSettings { Seed = seed, HumanErrors = false, PlayerSideMargin = 1, SideMargin = 0.8f, PlayerOverlap = 5, IsRace = true });
        var bot = new RaceBot { Id = 0, Name = "M", Car = new CarSpec(), Driver = DriverProfile.FromLevel(R(85, 91), R(0, 16)), RemainingLaps = int.MaxValue };
        bot.Driver.Personality = Personality.Defaults()[seed % 4].Personality;
        world.Bots.Add(bot);
        double s;
        float v, off, lat = 0, back, side, pace = R(0.93f, 1.03f);
        switch (kind)
        {
            case 0: s = straight - R(60, 220); off = R(-1, 1); back = R(-1, 7); side = inner * R(3.4f, 4.6f); break;
            case 1: s = straight + R(100, 170); off = inner * R(0, 0.1f); back = R(-4, 5); side = -inner * R(2.9f, 4f); break;
            case 2: s = R(150, straight + 60); off = (rng.Next(2) * 2 - 1) * R(11, 13); back = R(110, 260); side = R(-1, 1); break;
            default: s = straight - R(30, 250); off = R(-1, 1); back = R(4.9f, 9); side = off + R(-0.8f, 0.8f); break;
        }
        v = limit[line.IndexAt((float)s)] * pace;
        if (kind == 2) v = R(4, 13);
        world.PlaceAt(bot, s - back, side, BotPhase.Racing);
        bot.Speed = kind == 2 ? limit[line.IndexAt(line.WrapS((float)(s - back)))] * 0.95f : v + (kind == 0 ? R(0, 4) : 0);
        world.Advance(0);
        world.StartRace(-60);
        world.Bots[0].Speed = kind == 2 ? limit[line.IndexAt(line.WrapS((float)(s - back)))] * 0.95f : v;
        var me = world.GetOrAddExternal(77);
        var sent = new Queue<(double T, Vector3 Pos, Vector3 Vel)>();
        double brakeAt = R(0.3f, 1.5f), start = bot.Distance;
        // about when the bot gets there: the other times nothing can happen
        double joinAt = Math.Max(0, back / MathF.Max(3, bot.Speed - v) - R(2.4f, 3.8f));
        float joinTo = R(-1.5f, 1.5f), drift = R(1.5f, 3f), outTo = R(3, 5.5f);
        for (double t = dt; t < 7; t += dt)
        {
            int at = line.IndexAt(line.WrapS((float)s));
            float target = limit[at] * pace, goal = off, most = 1.5f;
            if (kind == 1) { goal = -inner * outTo; most = drift; }
            if (kind == 2 && t > joinAt) { goal = joinTo; most = 4; if (MathF.Abs(off) > 5) target = v; }
            else if (kind == 2) target = v;
            if (kind == 3 && t > brakeAt && t < brakeAt + 1) target = 0;
            v = MathF.Max(2, v + Math.Clamp((target - v) / 0.1f, -12.5f, kind == 2 ? 4 : 5) * dt);
            if (kind != 2) goal = Math.Clamp(goal, -line.RoomMinus[at] + 1.1f, line.RoomPlus[at] - 1.1f);
            lat += Math.Clamp(Math.Clamp((goal - off) * 1.2f, -most, most) - lat, -6 * dt, 6 * dt);
            off += lat * dt;
            s += v * dt / MathF.Max(0.5f, 1 - line.Curvature[at] * off);
            sent.Enqueue((t, line.PositionAt((float)s, off), line.ForwardAt((float)s) * v + line.LateralAt((float)s) * lat));
            if (sent.Peek().T <= t - 0.04) { var m = sent.Dequeue(); world.UpdateExternal(me, m.Pos, m.Vel, true, m.T); }
            float bv = bot.Speed, bl = bot.LateralSpeed;
            world.Advance(t);
            float ds = line.Delta(line.WrapS((float)s), line.WrapS((float)bot.Distance)), dOff = bot.Offset - off;
            log?.Invoke($"  t={t:F2} s={line.WrapS((float)s):F0} ds={ds:F1} his {off:F1} ({lat:F1}) {v * 3.6f:F0} bot {bot.Offset:F1} ({bot.LateralSpeed:F1}) {bot.Speed * 3.6f:F0} ot={bot.OvertakeTargetId}");
            if (MathF.Abs(ds) > (bot.Car.Length + me.Length) / 2 || MathF.Abs(dOff) > (bot.Car.Width + me.Width) / 2) continue;
            bool beside = MathF.Abs(dOff) > 1.5f;
            if (ds > 0 && !beside) break; // he ran into the back of it himself
            return new Meeting(true, bv - v, (lat - bl) * MathF.Sign(dOff), 0);
        }
        return new Meeting(false, 0, 0, (float)(bot.Distance - start));
    }

    public static (int Touched, int Hard, float Gained) MeetAll(RacingLine line, int kind, int runs, Action<string>? log = null)
    {
        int touched = 0, hard = 0;
        float gained = 0;
        for (int k = 0; k < runs; k++)
        {
            var m = Meet(line, kind, k);
            if (m.Touched) { touched++; if (m.Closing * 3.6f > 10 || m.Sideways > 1.5f) hard++; log?.Invoke($"{Meetings[kind]} seed {k}: closing {m.Closing * 3.6f:F0} km/h, sideways {m.Sideways:F1} m/s"); }
            else gained += m.BotGained;
        }
        return (touched, hard, gained / Math.Max(1, runs - touched));
    }

    public override string ToString() =>
        $"{Races} races: rear {Rear} (hard {HardRear}, worst {WorstRear:F0} km/h), side {Side} (hard {HardSide}, worst {WorstSide:F1} m/s), {Close / Seconds:P0} of the time close, passes {Passes}, he passed {Lost}, attacks {Attacks}, defends {Defends}, side by side {SideBySide / Races:F0} s a race, under attack {UnderAttack / Races:F0} s a race; "
        + string.Join("; ", Why.OrderByDescending(x => x.Value).Select(x => $"{x.Key} {x.Value}"));

    public static int Run(Options o)
    {
        var line = new RacingLine(o.Has("track") ? FastLaneFile.Read(Path.Combine(o.Get("track")!, "ai", "fast_lane.ai")) : SelfTest.SyntheticTrack());
        if (o.Has("meet"))
        {
            if (o.Has("seed")) { Meet(line, o.Int("meet", 0), o.Int("seed", 0), Console.WriteLine); return 0; }
            for (int k = 0; k < Meetings.Length; k++)
            {
                var (touched, hard, gained) = MeetAll(line, k, 200, o.Has("verbose") ? Console.WriteLine : null);
                Console.WriteLine($"{Meetings[k]}: {touched} of 200 touched, {hard} hard, the bot drove {gained:F0} m in the others");
            }
            return 0;
        }
        foreach (float pace in o.Has("pace") ? new[] { o.Float("pace", 1) } : [0.9f, 0.97f, 1.04f])
        {
            var c = new CloseRacing { Log = o.Has("verbose") ? Console.WriteLine : null, WatchBot = o.Int("bot", -1), WatchFrom = o.Float("from", 0) };
            for (int k = o.Int("first", 0); k < o.Int("races", 10); k++) c.Race(line, 100 + k, pace, 180);
            Console.WriteLine($"pace {pace:F2} {c}");
        }
        return 0;
    }
}
