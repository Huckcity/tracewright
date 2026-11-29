"""Import a Specctra session into a board: import_ses.py in.kicad_pcb in.ses out.kicad_pcb"""
import sys, pcbnew
b = pcbnew.LoadBoard(sys.argv[1])
ok = pcbnew.ImportSpecctraSES(b, sys.argv[2])
print("import", ok, "tracks", len(b.GetTracks()))
pcbnew.SaveBoard(sys.argv[3], b, True)
