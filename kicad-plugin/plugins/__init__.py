"""Tracewright autorouter — KiCad action plugin."""
try:
    from .plugin import TracewrightPlugin
    TracewrightPlugin().register()
except Exception as e:  # never break KiCad's plugin loading
    import traceback
    traceback.print_exc()
