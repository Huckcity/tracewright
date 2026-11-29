"""Export a Specctra DSN from a board: export_dsn.py in.kicad_pcb out.dsn"""
import sys, pcbnew
b = pcbnew.LoadBoard(sys.argv[1])
print("export", pcbnew.ExportSpecctraDSN(b, sys.argv[2]))
