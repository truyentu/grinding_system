namespace Pressbrake.Hmi.Avalonia.Rendering;

/// <summary>
/// Foil Hinge Tree (<c>STEP-3D-U3</c>) live frame extension on <see cref="NativePressbrakeSceneStore"/>.
/// Allows 60 fps articulated sheet-metal Foil frames (with CAD black edges and red collision highlights)
/// to drive <see cref="OpenGlScene3DControl"/> in <c>DM04-BEND-SEQ</c> and <c>DM06-AUTO</c>.
/// </summary>
public sealed partial class NativePressbrakeSceneStore
{
    private FoilHingeKinematicsClient.FoilRenderFrame? _activeFoilFrame;
    private long _foilRev;

    public bool HasActiveFoilFrame
    {
        get { lock (_sync) return _activeFoilFrame is not null; }
    }

    public long FoilRevision
    {
        get { lock (_sync) return _foilRev; }
    }

    public FoilHingeKinematicsClient.FoilRenderFrame? GetActiveFoilFrame()
    {
        lock (_sync) return _activeFoilFrame;
    }

    public void SetActiveFoilFrame(FoilHingeKinematicsClient.FoilRenderFrame? frame)
    {
        lock (_sync)
        {
            _activeFoilFrame = frame;
            _foilRev++;
            _sceneRev++;
        }
        SceneChanged?.Invoke();
    }
}
