"""Tracewright action plugin: options dialog and progress reporting."""
import os

import pcbnew
import wx

from . import core


class OptionsDialog(wx.Dialog):
    def __init__(self, parent, opts):
        super().__init__(parent, title="Tracewright autorouter", style=wx.DEFAULT_DIALOG_STYLE | wx.RESIZE_BORDER)
        s = wx.BoxSizer(wx.VERTICAL)
        g = wx.FlexGridSizer(0, 2, 6, 10)
        g.AddGrowableCol(1)
        self.time = wx.SpinCtrl(self, min=10, max=7200, initial=int(opts["time"]))
        self.via = wx.TextCtrl(self, value=str(opts["via_cost"]))
        self.zones = wx.Choice(self, choices=["auto", "ignore", "skip"])
        self.zones.SetStringSelection(opts["zones"])
        self.layers = wx.TextCtrl(self, value=opts["layers"])
        self.skip = wx.TextCtrl(self, value=opts["skip_nets"])
        self.rip = wx.CheckBox(self, label="Remove existing tracks and vias first")
        self.rip.SetValue(bool(opts["rip_up"]))
        for label, ctrl in (
            ("Time budget (s)", self.time),
            ("Via cost (mm of track)", self.via),
            ("Copper zones", self.zones),
            ("Layers (blank = signal layers)", self.layers),
            ("Nets to skip (comma separated)", self.skip),
        ):
            g.Add(wx.StaticText(self, label=label), 0, wx.ALIGN_CENTER_VERTICAL)
            g.Add(ctrl, 1, wx.EXPAND)
        s.Add(g, 0, wx.EXPAND | wx.ALL, 12)
        s.Add(self.rip, 0, wx.LEFT | wx.RIGHT | wx.BOTTOM, 12)
        s.Add(wx.StaticText(self, label="Existing tracks are kept and only missing connections are routed.\n"
                                         "Zones: auto predicts each pour and joins pads to it; refill zones after routing (B)."),
              0, wx.LEFT | wx.RIGHT | wx.BOTTOM, 12)
        s.Add(self.CreateStdDialogButtonSizer(wx.OK | wx.CANCEL), 0, wx.EXPAND | wx.ALL, 8)
        self.SetSizerAndFit(s)

    def values(self):
        return {
            "time": self.time.GetValue(),
            "via_cost": float(self.via.GetValue() or 2.0),
            "zones": self.zones.GetStringSelection(),
            "layers": self.layers.GetValue(),
            "skip_nets": self.skip.GetValue(),
            "rip_up": self.rip.GetValue(),
        }


class TracewrightPlugin(pcbnew.ActionPlugin):
    opts = dict(core.DEFAULTS)

    def defaults(self):
        self.name = "Tracewright autorouter"
        self.category = "Routing"
        self.description = "Route unconnected nets with the Tracewright autorouter"
        self.show_toolbar_button = True
        self.icon_file_name = os.path.join(os.path.dirname(__file__), "icon.png")

    def Run(self):
        board = pcbnew.GetBoard()
        parent = wx.GetActiveWindow()
        try:
            core.find_binary()
        except FileNotFoundError as e:
            wx.MessageBox(str(e), "Tracewright", wx.OK | wx.ICON_ERROR, parent)
            return
        dlg = OptionsDialog(parent, self.opts)
        if dlg.ShowModal() != wx.ID_OK:
            dlg.Destroy()
            return
        TracewrightPlugin.opts = dlg.values()
        dlg.Destroy()

        # Routing runs in the foreground with a busy cursor: the pcbnew API
        # must be used from the GUI thread.
        busy = wx.BusyInfo("Tracewright is routing… (up to %d s)" % TracewrightPlugin.opts["time"], parent)
        try:
            stats = core.route_board(board, TracewrightPlugin.opts)
        except Exception as e:
            del busy
            wx.MessageBox(str(e), "Tracewright", wx.OK | wx.ICON_ERROR, parent)
            return
        del busy
        pcbnew.Refresh()
        total = stats.get("connections_total", 0)
        done = stats.get("connections_routed", 0)
        pct = 100.0 * done / total if total else 100.0
        msg = "Routed %d of %d connections (%.1f%%)\n%d tracks and %d vias added in %.1f s.\n\nPress B to refill zones, then run DRC." % (
            done, total, pct, stats.get("added_tracks", 0), stats.get("added_vias", 0), stats.get("seconds", 0))
        un = stats.get("unrouted") or []
        if un:
            msg += "\n\nUnrouted:\n  " + "\n  ".join(un[:15]) + ("\n  …" if len(un) > 15 else "")
        wx.MessageBox(msg, "Tracewright", wx.OK | wx.ICON_INFORMATION, parent)
