"""Optional SVG -> opaque PNG with existing Linux librsvg/cairo, no pip packages.

Sizing needs only SVG; this utility makes visual review possible in this WSL
image. Usage: python -m arm4.preview (renders only results/*.svg).
"""
import ctypes as C
import os
from pathlib import Path


def render(path):
    path = Path(path).resolve()
    os.environ.setdefault("XDG_CACHE_HOME", str(path.parents[2]/".cache"))
    rsvg = C.CDLL("librsvg-2.so.2")
    cairo = C.CDLL("libcairo.so.2")
    gobject = C.CDLL("libgobject-2.0.so.0")
    rsvg.rsvg_handle_new_from_file.argtypes = [C.c_char_p, C.c_void_p]
    rsvg.rsvg_handle_new_from_file.restype = C.c_void_p
    rsvg.rsvg_handle_render_cairo.argtypes = [C.c_void_p, C.c_void_p]
    rsvg.rsvg_handle_render_cairo.restype = C.c_int
    cairo.cairo_image_surface_create.argtypes = [C.c_int, C.c_int, C.c_int]
    cairo.cairo_image_surface_create.restype = C.c_void_p
    cairo.cairo_create.argtypes = [C.c_void_p]
    cairo.cairo_create.restype = C.c_void_p
    cairo.cairo_set_source_rgb.argtypes = [C.c_void_p, C.c_double, C.c_double, C.c_double]
    cairo.cairo_paint.argtypes = [C.c_void_p]
    cairo.cairo_surface_write_to_png.argtypes = [C.c_void_p, C.c_char_p]
    cairo.cairo_surface_write_to_png.restype = C.c_int
    cairo.cairo_destroy.argtypes = [C.c_void_p]
    cairo.cairo_surface_destroy.argtypes = [C.c_void_p]
    gobject.g_object_unref.argtypes = [C.c_void_p]
    handle = rsvg.rsvg_handle_new_from_file(os.fsencode(path), None)
    if not handle:
        raise RuntimeError(f"Cannot read {path}")
    # Matches the fixed standalone SVG plot canvas.
    surface = cairo.cairo_image_surface_create(0, 820, 380)
    context = cairo.cairo_create(surface)
    try:
        cairo.cairo_set_source_rgb(context, 1, 1, 1)
        cairo.cairo_paint(context)
        if not rsvg.rsvg_handle_render_cairo(handle, context):
            raise RuntimeError(f"Cannot render {path}")
        output = path.with_suffix(".png")
        if cairo.cairo_surface_write_to_png(surface, os.fsencode(output)):
            raise RuntimeError(f"Cannot write {output}")
        print(output)
    finally:
        cairo.cairo_destroy(context)
        cairo.cairo_surface_destroy(surface)
        gobject.g_object_unref(handle)


if __name__ == "__main__":
    for svg in sorted((Path(__file__).parent/"results").glob("*.svg")):
        render(svg)
