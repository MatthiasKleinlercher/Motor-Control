namespace MotorPanelV2.Models
{
    public sealed class OscilloscopeFrame
    {
        public uint Sequence { get; init; }
        public int SampleCount { get; init; }
        public float FrequencyHz { get; init; }

        public float[] Va { get; init; } = [];
        public float[] Vb { get; init; } = [];
        public float[] Vc { get; init; } = [];

        public float[] Ia { get; init; } = [];
        public float[] Ib { get; init; } = [];
        public float[] Ic { get; init; } = [];
    }
}
