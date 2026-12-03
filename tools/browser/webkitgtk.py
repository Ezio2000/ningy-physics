"""Opens a URL in a WebKitGTK web view (JavaScriptCore, the engine family of
Safari) for `pnpm test:browser -- --command`. The page reports its results
to the harness itself; this window only has to load it. Needs a display,
for example: xvfb-run -a python3.12 tools/browser/webkitgtk.py {url}"""
import sys

import gi

gi.require_version("Gtk", "3.0")
gi.require_version("WebKit2", "4.1")
from gi.repository import Gtk, WebKit2  # noqa: E402

print(
    f"WebKitGTK {WebKit2.get_major_version()}.{WebKit2.get_minor_version()}.{WebKit2.get_micro_version()}",
    flush=True,
)
window = Gtk.Window()
view = WebKit2.WebView()
settings = view.get_settings()
settings.set_enable_javascript(True)
settings.set_enable_developer_extras(False)
window.add(view)
window.set_default_size(800, 600)
window.connect("destroy", Gtk.main_quit)
view.load_uri(sys.argv[1])
window.show_all()
Gtk.main()
