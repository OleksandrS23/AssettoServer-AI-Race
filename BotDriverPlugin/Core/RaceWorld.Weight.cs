using System.Numerics;

namespace BotDriverPlugin.Core;

public sealed partial class RaceBot
{
    /// <summary>Weight moved to the rear axle by the acceleration (share of the car's weight, − = to the front under braking), with the car's lag.</summary>
    public float WeightShift { get; internal set; }
    /// <summary>How much of their grip the front and the rear tyres are using (1 = all of it).</summary>
    public float FrontUse { get; internal set; }
    public float RearUse { get; internal set; }
    /// <summary>Heading of the car against the way it goes, from the slip of the tyres (rad, + = towards +offset). On top of <see cref="Yaw"/>.</summary>
    public float SlipYaw { get; internal set; }
    internal float SlipSteerDeg;
    public int SlideCount { get; internal set; }
    /// <summary>Slides that began because the rear tyres were asked for more than they had: on the throttle, and on the brakes in the corner.</summary>
    public int PowerSlides { get; internal set; }
    public int EntrySlides { get; internal set; }
}

/// <summary>
/// Weight and tyres. The weight moves to the rear on the throttle and to the front on the brakes (mass x acceleration x height of the
/// centre of gravity / wheelbase), and an axle has as much grip as weight on it, used for cornering and for driving or braking together
/// (friction circle). From that:
/// - the drive out of a corner is limited by what cornering leaves to the driven tyres,
/// - a driver's clumsy moment only becomes a slide when the rear tyres really are asked for more than they have,
/// - the cars drive their corners with a small slip angle instead of exactly along their path.
/// Textbook formulas with the data of each car; the bots still follow their line and plan (no simulated wheels).
/// </summary>
public sealed partial class RaceWorld
{
    /// <summary>Slip angle (rad) at which a tyre has its most grip.</summary>
    private const float PeakSlip = 0.09f;
    /// <summary>A tyre with more weight on it has a little less grip for each kg.</summary>
    private const float LoadExponent = 0.9f;
    /// <summary>Clumsy moments with the throttle for each slide there was without weight and tyres (keeps their number about the same).</summary>
    private const float ThrottleErrors = 4f;

    /// <summary>Grip per kg of the whole car here (m/s²): tyres, downforce, and what a crest takes away.</summary>
    private float GripHere(RaceBot me, float phys)
    {
        var car = me.Car;
        float v2 = me.Speed * me.Speed;
        int i = Line.IndexAt(Line.WrapS((float)me.Distance));
        float a = car.LateralGrip * (CarSpec.G + v2 * Line.VerticalCurvature[i]) + car.Downforce * v2 / me.MassRatio;
        return MathF.Max(0.3f * car.LateralGrip * CarSpec.G, a) * phys;
    }

    /// <summary>Weight shift (share of the weight, + = to the rear) that an acceleration gives.</summary>
    private static float ShiftFor(RaceBot me, float accel, float grip, float phys)
        => Math.Clamp(accel * me.Car.CgHeight / me.Car.Wheelbase * me.Car.LateralGrip * phys / MathF.Max(1, grip), -0.3f, 0.3f);

    /// <summary>Grip of the rear axle, in m/s² of the whole car.</summary>
    private static float RearGrip(RaceBot me, float grip, float shift)
    {
        float still = 1 - me.Car.FrontWeight, now = Math.Clamp(still + shift, 0.08f, 0.92f);
        return grip * still * MathF.Pow(now / still, LoadExponent);
    }

    private static float FrontGrip(RaceBot me, float grip, float shift)
    {
        float still = me.Car.FrontWeight, now = Math.Clamp(still - shift, 0.08f, 0.92f);
        return grip * still * MathF.Pow(now / still, LoadExponent);
    }

    /// <summary>The most a car can pull (m/s², drag not taken off) with the grip that cornering leaves to its driven tyres.</summary>
    private float TractionLimit(RaceBot me, float phys)
    {
        float grip = GripHere(me, phys);
        float side = me.Speed * me.Speed * MathF.Abs(CurvatureAtOffset(Line.WrapS((float)me.Distance), me.Offset));
        float df = me.Car.DriveFront;
        // each axle limits its own share of the drive
        float Axle(float axleGrip, float weight) => MathF.Sqrt(MathF.Max(0.04f * axleGrip * axleGrip, axleGrip * axleGrip - side * weight * side * weight));
        float rear = df < 1 ? Axle(RearGrip(me, grip, me.WeightShift), 1 - me.Car.FrontWeight) / (1 - df) : float.MaxValue;
        float front = df > 0 ? Axle(FrontGrip(me, grip, me.WeightShift), me.Car.FrontWeight) / df : float.MaxValue;
        // with drive on both axles the differentials move part of it to the one that has grip left
        return df is > 0 and < 1 ? 0.5f * (MathF.Min(rear, front) + MathF.Min(MathF.Max(rear, front), 2 * MathF.Min(rear, front))) : MathF.Min(rear, front);
    }

    /// <summary>How much of the rear grip a car needs for cornering plus <paramref name="pull"/> (m/s² at the tyres, − = braking).</summary>
    private float RearUseFor(RaceBot me, float phys, float pull)
    {
        float grip = GripHere(me, phys);
        float side = me.Speed * me.Speed * MathF.Abs(CurvatureAtOffset(Line.WrapS((float)me.Distance), me.Offset)) * (1 - me.Car.FrontWeight);
        float along = pull * (pull > 0 ? 1 - me.Car.DriveFront : 1 - me.Car.BrakeFront);
        return MathF.Sqrt(side * side + along * along)
            // asked for at once: only half of the weight that it moves has arrived by then
            / RearGrip(me, grip, (me.WeightShift + ShiftFor(me, pull, grip, phys)) / 2);
    }

    /// <summary>After the speed update: where the weight is, how hard the tyres work and the slip angle that goes with it.</summary>
    private void UpdateWeight(RaceBot me, float dt, float phys)
    {
        if (!Settings.WeightAndTyres || me.Phase == BotPhase.Grid)
        {
            me.WeightShift = me.FrontUse = me.RearUse = me.SlipYaw = me.SlipSteerDeg = 0;
            return;
        }
        float s = Line.WrapS((float)me.Distance), v = me.Speed;
        float slope = -CarSpec.G * Line.ForwardAt(s).Y;
        float drag = me.Car.DragCoefficient * v * v;
        float pull = me.Accel - slope + drag; // what the tyres do: the air and the hill are not theirs
        float grip = GripHere(me, phys);
        me.WeightShift += (ShiftFor(me, me.Accel - slope, grip, phys) - me.WeightShift) * MathF.Min(1, dt / 0.12f);

        float k = CurvatureAtOffset(s, me.Offset), side = v * v * MathF.Abs(k), wf = me.Car.FrontWeight;
        float driveFront = pull > 0 ? me.Car.DriveFront : me.Car.BrakeFront;
        float Use(float cornering, float along, float has) => MathF.Sqrt(cornering * cornering + along * along) / has;
        float front = Use(side * wf, pull * driveFront, FrontGrip(me, grip, me.WeightShift));
        float rear = Use(side * (1 - wf), pull * (1 - driveFront), RearGrip(me, grip, me.WeightShift));
        float smooth = MathF.Min(1, dt / 0.15f);
        me.FrontUse += (front - me.FrontUse) * smooth;
        me.RearUse += (rear - me.RearUse) * smooth;

        // slip angle: nearly in proportion to the load, more and more towards the limit (brush tyre); only the part that corners
        static float Slip(float use) => PeakSlip * (1 - MathF.Cbrt(1 - Math.Clamp(use, 0, 0.97f)));
        float sideFront = MathF.Min(1, side * wf / MathF.Max(0.1f, front * FrontGrip(me, grip, me.WeightShift)));
        float sideRear = MathF.Min(1, side * (1 - wf) / MathF.Max(0.1f, rear * RearGrip(me, grip, me.WeightShift)));
        float slipFront = Slip(me.FrontUse) * sideFront, slipRear = Slip(me.RearUse) * sideRear;
        // the rear axle runs on a tighter circle than the middle of the car: slowly round a hairpin the nose points out of it, fast it points in
        float toRear = me.Car.Wheelbase * wf;
        float fade = Math.Clamp((v - 3) / 7, 0, 1); // rolling: the tyres hardly slip
        float want = fade * MathF.Sign(k) * (slipRear - MathF.Min(0.06f, toRear * MathF.Abs(k)));
        me.SlipYaw += (want - me.SlipYaw) * smooth;
        me.SlipSteerDeg += (fade * MathF.Sign(k) * (slipFront - slipRear) * 180 / MathF.PI - me.SlipSteerDeg) * smooth;
    }

    /// <summary>
    /// The driver is clumsy with the throttle on the way out of a corner: all of it at once. It is a slide if the driven rear tyres can't
    /// take it: a slow corner and a strong engine, a wet track or worn tyres, but not a fast corner full of downforce.
    /// </summary>
    private bool StampsOnThrottle(RaceBot me, float phys, float turn, float errors)
    {
        float engine = me.Car.AccelAt(me.Speed, 1) / me.MassRatio + me.Car.DragCoefficient * me.Speed * me.Speed;
        float over = RearUseFor(me, phys, engine) - 1;
        if (me.Car.HasTc) over -= 0.12f; // the electronics take the worst of it
        if (over <= 0) { Diag("throttle: held"); return false; }
        me.PowerSlides++;
        Diag("throttle: slide");
        float sev = Math.Clamp(0.25f + 3f * over * (0.5f + _rng.NextSingle()), 0.25f, 1);
        if (Settings.Spins && sev > 0.6f && _rng.NextSingle() < 0.18f * errors * sev)
        {
            StartSpin(me, turn, sev);
            return true;
        }
        StartMistake(me, MistakeKind.Slide, turn, sev, 1.2f + 0.9f * sev);
        me.MistakeTargetOffset = me.Offset - turn * (0.4f + 1.0f * sev);
        return true;
    }

    /// <summary>
    /// On the brakes, or suddenly off the throttle, while cornering hard: the weight is on the nose and the light rear can step out. Once
    /// per corner, when the rear tyres are over their limit.
    /// </summary>
    private void LightRear(RaceBot me)
    {
        if (!me.InCorner) { me.LightRearRolled = false; return; }
        if (me.LightRearRolled || me.WeightShift > -0.03f || me.RearUse < 1.02f || !MistakesAllowed(me)) return;
        me.LightRearRolled = true;
        float e = ErrorLevel(me);
        if (_rng.NextSingle() >= 0.10f * e) { Diag("light rear: caught"); return; }
        Diag("light rear: slide");
        me.EntrySlides++;
        float turn = MathF.Sign(Line.CurvatureAt(Line.WrapS((float)me.Distance)));
        float sev = Math.Clamp(0.25f + 2f * (me.RearUse - 1) * (0.5f + _rng.NextSingle()), 0.25f, 0.8f);
        StartMistake(me, MistakeKind.Slide, turn, sev, 1.1f + 0.7f * sev);
        me.MistakeTargetOffset = me.Offset - turn * (0.3f + 0.7f * sev);
    }

    /// <summary>Chance that braking too late ends with a loose rear instead of locked fronts: which axle runs out of grip first.</summary>
    private float LooseUnderBraking(RaceBot me, float phys)
    {
        float brake = me.Car.BrakeAt(me.Speed, phys, me.MassRatio), grip = GripHere(me, phys), shift = ShiftFor(me, -brake, grip, phys);
        float rear = brake * (1 - me.Car.BrakeFront) / RearGrip(me, grip, shift), front = brake * me.Car.BrakeFront / FrontGrip(me, grip, shift);
        // ABS lets go of a rear wheel that is about to lock
        return Math.Clamp((rear / front - 1) * 0.6f, 0, 0.4f) * (me.Car.HasAbs ? 0.4f : 1);
    }

    private void StartSpin(RaceBot me, float turn, float sev)
    {
        StartMistake(me, MistakeKind.Spin, turn, sev, 60f);
        RaiseYellow(me.Id, true, Line.WrapS((float)me.Distance), "spin");
        me.SpinPhase = 0;
        me.SpinAngle = turn * MathF.PI * (0.9f + 0.8f * _rng.NextSingle());
        me.SpinCount++;
    }
}
