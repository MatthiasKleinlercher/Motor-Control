using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace MotorPanel.MotorPanel.Services
{
    //internal class JLinkConnectionException
    //{
    //}

    public sealed class JLinkConnectionException : Exception
    {
        public JLinkConnectionException(string message) : base(message) { }

        public JLinkConnectionException(string message, Exception innerException)
            : base(message, innerException) { }
    }
}
