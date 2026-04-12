using System;

namespace MotorPanelV2.Services
{
    public sealed class JLinkConnectionException : Exception
    {
        public JLinkConnectionException(string message) : base(message)
        {
        }

        public JLinkConnectionException(string message, Exception innerException)
            : base(message, innerException)
        {
        }
    }
}
