using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace Com_ELF.Services
{
    public sealed class JLinkConnectionException : Exception
    {
        public JLinkConnectionException(string message) : base(message) { }

        public JLinkConnectionException(string message, Exception innerException)
            : base(message, innerException) { }
    }
}
