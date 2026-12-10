// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    /// <summary>Page background for NOMAD views. NOMADMainScreen owns the page padding.</summary>
    public abstract class NOMADViewBase : UserControl
    {
        protected NOMADViewBase()
        {
            BackColor = NOMADTheme.BG_DARK;
            Dock = DockStyle.Fill;
        }
    }
}
