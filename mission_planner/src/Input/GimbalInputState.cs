// SPDX-License-Identifier: Apache-2.0
using System;
namespace NOMAD.MissionPlanner
{
    // Reconnecting or losing input requires a real centered sample before further stick motion.
    internal sealed class GimbalInputState
    {
        private long _generation = -1;
        private long _binding = -1;
        private bool _centered, _moving;
        private readonly Action _ended;
        // ended: a movement stopped. The operator released the stick, its input was lost, or something else took the gimbal.
        internal GimbalInputState(Action ended = null) { _ended = ended; }
        internal void Reset()
        {
            _centered = false;
            Moving(false);
        }
        internal bool CanMove(bool valid, float x, float y, long generation, long binding = 0) =>
            Moving(Sample(valid, x, y, generation, binding));
        private bool Moving(bool moving)
        {
            bool ended = _moving && !moving;
            _moving = moving;
            if (ended) { _ended?.Invoke(); }
            return moving;
        }
        private bool Sample(bool valid, float x, float y, long generation, long binding)
        {
            if (_generation != generation || _binding != binding)
            {
                _generation = generation;
                _binding = binding;
                _centered = false;
            }
            if (!valid || float.IsNaN(x) || float.IsNaN(y) || float.IsInfinity(x) ||
                float.IsInfinity(y) || Math.Abs(x) > 1 || Math.Abs(y) > 1)
            {
                _centered = false;
                return false;
            }
            if (x == 0 && y == 0)
            {
                _centered = true;
                return false;
            }
            return _centered;
        }
    }
}
