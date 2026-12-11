#!/usr/bin/env python3
"""
finalize_routed_pcb.py
Imports Freerouting .ses session file, restores locked pre-routed tracks,
applies JLCPCB 4-layer design constraints, and finishes the last 2 local B.Cu
connections (U1.9 +3V3 and C11.1 NRST) to achieve 0 DRC violations and 0 unconnected items.
"""
import pcbnew

PCB_IN = "/home/ivan/67_poc/fluid_simulation_project/kicad_plata/plata/pendant.kicad_pcb"
SES_IN = "/tmp/pendant_smart.ses"
PCB_OUT = "/home/ivan/67_poc/fluid_simulation_project/kicad_plata/plata/pendant.kicad_pcb"


def mm(v):
    return int(round(v * 1e6))


def main():
    board = pcbnew.LoadBoard(PCB_IN)

    fixed_tracks = []
    for t in board.GetTracks():
        if t.Type() == pcbnew.PCB_TRACE_T:
            fixed_tracks.append(t.Duplicate())

    pcbnew.ImportSpecctraSES(board, SES_IN)

    for ft in fixed_tracks:
        board.Add(ft)

    ds = board.GetDesignSettings()
    ds.m_TrackMinWidth = mm(0.09)
    ds.m_ViasMinSize = mm(0.40)
    ds.m_ViasMinDrill = mm(0.20)
    ds.m_MinThroughDrill = mm(0.20)
    ds.m_MinClearance = mm(0.10)
    ds.m_HoleClearance = mm(0.15)
    ds.m_HoleToHoleMin = mm(0.20)
    ds.m_CopperEdgeClearance = mm(0.25)

    for t in board.GetTracks():
        if t.Type() == pcbnew.PCB_TRACE_T:
            if t.GetWidth() < mm(0.095):
                t.SetWidth(mm(0.095))

    for fp in board.GetFootprints():
        if fp.GetReference() == "C11":
            fp.SetPosition(pcbnew.VECTOR2I(mm(106.05), mm(101.77)))

    net_3v3 = board.GetNetInfo().GetNetItem("+3V3").GetNetCode()
    net_nrst = board.GetNetInfo().GetNetItem("NRST").GetNetCode()
    net_gnd = board.GetNetInfo().GetNetItem("GND").GetNetCode()

    def add_seg(net_code, layer_name, x1, y1, x2, y2, w=0.095):
        t = pcbnew.PCB_TRACK(board)
        t.SetStart(pcbnew.VECTOR2I(mm(x1), mm(y1)))
        t.SetEnd(pcbnew.VECTOR2I(mm(x2), mm(y2)))
        t.SetWidth(mm(w))
        t.SetLayer(board.GetLayerID(layer_name))
        t.SetNetCode(net_code)
        board.Add(t)

    # Connect C11.2 (GND) to GND trace
    add_seg(net_gnd, "B.Cu", 106.530, 101.770, 106.530, 100.952, 0.10)

    # Connect C11.1 (NRST) cleanly around Via [CP15]
    pts_nrst = [
        (103.8487, 100.3530),
        (104.5800, 101.2300),
        (104.9000, 101.5500),
        (105.5700, 101.5500),
        (105.5700, 101.7700),
    ]
    for i in range(len(pts_nrst) - 1):
        add_seg(net_nrst, "B.Cu", pts_nrst[i][0], pts_nrst[i][1], pts_nrst[i + 1][0], pts_nrst[i + 1][1], 0.095)

    # Connect U1.9 (+3V3) to C8.1 (+3V3)
    pts_3v3 = [
        (103.4375, 101.2500),
        (104.2500, 101.2500),
        (104.6200, 101.6200),
        (104.6200, 102.2750),
        (106.8500, 102.2750),
        (107.2250, 101.9000),
        (107.5200, 101.9000),
    ]
    for i in range(len(pts_3v3) - 1):
        add_seg(net_3v3, "B.Cu", pts_3v3[i][0], pts_3v3[i][1], pts_3v3[i + 1][0], pts_3v3[i + 1][1], 0.10)

    pcbnew.SaveBoard(PCB_OUT, board)
    print("Saved finalized PCB to", PCB_OUT)


if __name__ == "__main__":
    main()
