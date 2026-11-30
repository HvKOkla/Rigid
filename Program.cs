using System;
using System.Numerics;
using Raylib_cs;

namespace Rigid;

public class Particle
{
    public Vector2 Position;
    public Vector2 PreviousPosition;
    public bool Pinned;

    public Particle(Vector2 position, bool pinned = false)
    {
        Position = position;
        PreviousPosition = position;
        Pinned = pinned;
    }
}

public class DistanceConstraint
{
    public Particle A, B;
    public float RestLength;

    public DistanceConstraint(Particle a, Particle b, float restLength)
    {
        A = a; B = b; RestLength = restLength;
    }

    public void Solve()
    {
        Vector2 delta = B.Position - A.Position;
        float distance = delta.Length();
        if (distance < 1e-6f) return;

        float difference = (distance - RestLength) / distance;
        Vector2 correction = delta * (0.5f * difference);

        if (!A.Pinned) A.Position += correction;
        if (!B.Pinned) B.Position -= correction;
    }
}

public static class Program
{
    private const int ScreenWidth = 1280;
    private const int ScreenHeight = 720;
    private const float Gravity = 9.81f * 100f;
    private const int SolverIterations = 20;

    public static void Main()
    {
        Raylib.InitWindow(ScreenWidth, ScreenHeight, "Rigid - Verlet Rope");
        Raylib.SetTargetFPS(60);

        // Build a rope of 20 particles, first one pinned in the middle-top.
        const int particleCount = 20;
        const float segmentLength = 25f;
        var particles = new Particle[particleCount];
        var constraints = new DistanceConstraint[particleCount - 1];

        Vector2 anchor = new(ScreenWidth / 2f, 100f);
        for (int i = 0; i < particleCount; i++)
        {
            particles[i] = new Particle(
                new Vector2(anchor.X + i * segmentLength, anchor.Y),
                pinned: i == 0);
        }
        for (int i = 0; i < constraints.Length; i++)
        {
            constraints[i] = new DistanceConstraint(particles[i], particles[i + 1], segmentLength);
        }

        while (!Raylib.WindowShouldClose())
        {
            float dt = Raylib.GetFrameTime();

            // 1. Verlet integration + gravity.
            foreach (var p in particles)
            {
                if (p.Pinned) continue;

                Vector2 velocity = p.Position - p.PreviousPosition;
                velocity *= 0.99f; // damping
                Vector2 acceleration = new(0f, Gravity);

                p.PreviousPosition = p.Position;
                p.Position += velocity + acceleration * (dt * dt);
            }

            // 2. Solve constraints.
            for (int iter = 0; iter < SolverIterations; iter++)
            {
                foreach (var c in constraints)
                    c.Solve();
            }

            // 3. Draw.
            Raylib.BeginDrawing();
            Raylib.ClearBackground(Color.Black);

            for (int i = 0; i < constraints.Length; i++)
            {
                Raylib.DrawLineV(particles[i].Position, particles[i + 1].Position, Color.RayWhite);
            }
            foreach (var p in particles)
            {
                Raylib.DrawCircleV(p.Position, p.Pinned ? 6f : 4f,
                    p.Pinned ? Color.Red : Color.SkyBlue);
            }

            Raylib.DrawText("Rigid - Verlet rope (drag with mouse later)", 10, 10, 20, Color.Gray);
            Raylib.EndDrawing();
        }

        Raylib.CloseWindow();
    }
}