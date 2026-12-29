using System.Numerics;
using TrackGeometry;
namespace BotDriverPlugin.Core;

/// <summary>
/// How the body of a car leans on its springs: how far it rolls and pitches for each m/s² it feels, and how fast it gets there.
/// Statics of a stiff body on four springs: the moment of the acceleration at the centre of gravity against the springs' and the
/// anti-roll bars' stiffness. Only what the other players see; it changes nothing in how the bot drives.
/// </summary>
public readonly record struct BodySprings(float RollPerAccel, float PitchPerAccel, float RollRate, float PitchRate)
{
    /// <summary>Share of the moment that goes through the springs; the rest is taken by the suspension arms (roll centre, anti-dive).</summary>
    private const float RollShare = 0.75f, PitchShare = 0.7f;

    /// <param name="springFront">Rate at each front wheel (N/m), and <paramref name="springRear"/> at each rear one.</param>
    /// <param name="barFront">Anti-roll bar (N/m of difference between the wheels), and <paramref name="barRear"/>.</param>
    /// <param name="frontWeight">Share of the weight on the front axle.</param>
    public static BodySprings From(float mass, float wheelbase, float frontWeight, float trackFront, float trackRear, float cgHeight,
        float springFront, float springRear, float barFront, float barRear)
    {
        // a mod can leave a value out or use a placeholder: springs with a usual natural frequency for the weight (1.3 to 6 Hz) then
        float SpringFor(float rate, float share)
        {
            float quarter = mass * share / 2;
            float At(float hz) => quarter * (2 * MathF.PI * hz) * (2 * MathF.PI * hz);
            return float.IsFinite(rate) && rate >= At(0.7f) ? MathF.Min(rate, At(6f)) : At(1.8f);
        }

        mass = Math.Clamp(mass, 300, 5000);
        frontWeight = Math.Clamp(frontWeight, 0.25f, 0.75f);
        wheelbase = Math.Clamp(wheelbase, 1.5f, 4.5f);
        trackFront = Math.Clamp(trackFront, 1f, 2.2f);
        trackRear = Math.Clamp(trackRear, 1f, 2.2f);
        cgHeight = float.IsFinite(cgHeight) ? Math.Clamp(cgHeight, 0.2f, 0.9f) : 0.45f;
        springFront = SpringFor(springFront, frontWeight);
        springRear = SpringFor(springRear, 1 - frontWeight);
        barFront = float.IsFinite(barFront) ? Math.Clamp(barFront, 0, 500_000) : 0;
        barRear = float.IsFinite(barRear) ? Math.Clamp(barRear, 0, 500_000) : 0;

        float toFront = wheelbase * (1 - frontWeight), toRear = wheelbase * frontWeight;
        float rollStiffness = trackFront * trackFront * (springFront / 2 + barFront) + trackRear * trackRear * (springRear / 2 + barRear);
        float pitchStiffness = 2 * springFront * toFront * toFront + 2 * springRear * toRear * toRear;
        // inertia of a box of the body's size
        float height = 2.4f * cgHeight, width = (trackFront + trackRear) / 2 + 0.2f, length = wheelbase + 1.6f;
        float rollInertia = mass * (width * width + height * height) / 12, pitchInertia = mass * (length * length + height * height) / 12;
        return new BodySprings(
            mass * cgHeight * RollShare / rollStiffness,
            mass * cgHeight * PitchShare / pitchStiffness,
            Math.Clamp(MathF.Sqrt(rollStiffness / rollInertia), 6, 20),
            Math.Clamp(MathF.Sqrt(pitchStiffness / pitchInertia), 6, 20));
    }
}

public sealed partial class RaceBot
{
    /// <summary>Roll of the body on its springs (rad, + = the +offset side up, like the track's camber in the pose).</summary>
    public float BodyRoll { get; internal set; }
    /// <summary>Pitch of the body on its springs (rad, + = nose up).</summary>
    public float BodyPitch { get; internal set; }
    internal float BodyRollSpeed, BodyPitchSpeed, BodyLateralSpeed;
}

public sealed partial class RaceWorld
{
    /// <summary>
    /// The game's clients hang the wheels from the body they are sent and find the road only within ±0.1 m of the wheels' rest: with these
    /// limits (4° and 2°) no corner of the car moves by more than that.
    /// </summary>
    public const float MaxBodyRoll = 0.07f, MaxBodyPitch = 0.035f;
    private const float BodyDamping = 0.6f, MaxBodyAccel = 30f;

    /// <summary>Moves the body on its springs for one step. Reads the driving and never writes to it.</summary>
    private void MoveBody(RaceBot bot, float dt)
    {
        if (!Settings.BodyMotion || bot.Phase is not (BotPhase.Racing or BotPhase.CoolDown or BotPhase.Grid))
        {
            bot.BodyRoll = bot.BodyPitch = bot.BodyRollSpeed = bot.BodyPitchSpeed = bot.BodyLateralSpeed = 0;
            return;
        }

        // what the car feels along the road and across it (+ = towards +offset), without the gravity that the slope takes: the pose
        // already lies on the road, and in a banked corner the body leans less
        float along = 0, across = 0;
        if (bot.Phase != BotPhase.Grid)
        {
            along = Math.Clamp(bot.Accel, -MaxBodyAccel, MaxBodyAccel);
            if (bot.InPitLane && PitLane is { } lane)
            {
                across = bot.Speed * bot.Speed * lane.Curvature[lane.IndexAt(bot.PitS)];
                bot.BodyLateralSpeed = 0;
            }
            else
            {
                float s = Line.WrapS((float)bot.Distance);
                across = bot.Speed * bot.Speed * CurvatureAtOffset(s, bot.Offset);
                // changing lanes: how fast the speed across the road changes
                if (dt > 1e-4f) across += Math.Clamp((bot.LateralSpeed - bot.BodyLateralSpeed) / dt, -6, 6);
                bot.BodyLateralSpeed = bot.LateralSpeed;
                along += CarSpec.G * Line.ForwardAt(s).Y;
                across += CarSpec.G * Line.LateralAt(s).Y;
            }
            across = Math.Clamp(across, -MaxBodyAccel, MaxBodyAccel);
            // sliding or spinning: the car no longer points where it goes
            if (bot.Yaw != 0)
            {
                var (sin, cos) = MathF.SinCos(bot.Yaw);
                (along, across) = (along * cos + across * sin, across * cos - along * sin);
            }
        }

        var springs = bot.Car.Springs;
        // the outside of the corner goes down, the nose goes down under braking
        (bot.BodyRoll, bot.BodyRollSpeed) = Swing(bot.BodyRoll, bot.BodyRollSpeed, across * springs.RollPerAccel * bot.MassRatio, springs.RollRate, MaxBodyRoll, dt);
        (bot.BodyPitch, bot.BodyPitchSpeed) = Swing(bot.BodyPitch, bot.BodyPitchSpeed, along * springs.PitchPerAccel * bot.MassRatio, springs.PitchRate, MaxBodyPitch, dt);
    }

    /// <summary>One step of a damped spring towards <paramref name="target"/>, in pieces short enough to stay stable with any step.</summary>
    private static (float Angle, float Speed) Swing(float angle, float speed, float target, float rate, float limit, float dt)
    {
        target = Math.Clamp(target, -limit, limit);
        int pieces = Math.Max(1, (int)MathF.Ceiling(dt / 0.01f));
        float h = dt / pieces;
        for (int i = 0; i < pieces; i++)
        {
            speed += h * (rate * rate * (target - angle) - 2 * BodyDamping * rate * speed);
            angle += h * speed;
        }
        if (!float.IsFinite(angle) || !float.IsFinite(speed)) return (0, 0);
        if (MathF.Abs(angle) > limit) return (MathF.CopySign(limit, angle), 0);
        return (angle, speed);
    }

    /// <summary>Curvature of the path a car takes beside the line (the inside of a corner is tighter).</summary>
    private float CurvatureAtOffset(float s, float offset)
    {
        float k = Line.CurvatureAt(s);
        if (MathF.Abs(k) <= 1e-5f) return k;
        float r = 1f / MathF.Abs(k) - offset * MathF.Sign(k);
        return MathF.Sign(k) / MathF.Max(r, 4f);
    }
}
