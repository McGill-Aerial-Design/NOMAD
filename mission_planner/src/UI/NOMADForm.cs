// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The NOMAD Authors
using System.Windows.Forms;

namespace NOMAD.MissionPlanner
{
    [global::MissionPlanner.Utilities.PreventTheming]
    public class NOMADForm : Form
    {
        // One font for every form: a form per fullscreen toggle must not leak a GDI font each time.
        private static readonly System.Drawing.Font SharedFont = NOMADTheme.Font();

        public NOMADForm()
        {
            BackColor = NOMADTheme.BG_DARK;
            ForeColor = NOMADTheme.TEXT_PRIMARY;
            Font = SharedFont;
        }
    }
}
