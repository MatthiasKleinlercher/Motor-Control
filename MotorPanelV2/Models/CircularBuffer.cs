using System;
using System.Collections.Generic;
using System.Text;

namespace MotorPanelV2.Models
{
    public sealed class CircularBuffer<T>
    {
        private readonly T[] _buffer;
        private int _index;
        private int _count;

        public CircularBuffer(int capacity)
        {
            if (capacity <= 0)
                throw new ArgumentOutOfRangeException(nameof(capacity));

            _buffer = new T[capacity];
        }

        public int Count => _count;
        public int Capacity => _buffer.Length;

        public void Add(T value)
        {
            _buffer[_index] = value;
            _index = (_index + 1) % _buffer.Length;
            if (_count < _buffer.Length)
                _count++;
        }

        public IReadOnlyList<T> Snapshot()
        {
            var result = new T[_count];
            int start = (_index - _count + _buffer.Length) % _buffer.Length;

            for (int i = 0; i < _count; i++)
            {
                result[i] = _buffer[(start + i) % _buffer.Length];
            }

            return result;
        }

        public void Clear()
        {
            _index = 0;
            _count = 0;
        }
    }
}
