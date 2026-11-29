"""Downloads aerial imagery around the landing target for the outside view's ground (visual only).

Source: USGS The National Map, NAIP imagery service (USDA and USGS). The USGS describes NAIP downloads from
The National Map as public domain; credit "USDA, USGS The National Map: Orthoimagery". Check the service's
terms before publishing anything made from it. Output goes to web/data/ground/ (not in git).

Run from the repo root:  python -I tools/earth/fetch_ground.py
"""

import json
import math
import os
import ssl
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

SERVICE = "https://imagery.nationalmap.gov/arcgis/rest/services/USGSNAIPImagery/ImageServer/exportImage"
# Landing target (HopperParams.hpp, LaunchSite). The sim's ENU origin.
LATITUDE = 25.996603
LONGITUDE = -97.158251
# (name, half width of the square [m], pixels per side)
LAYERS = (("near", 1000.0, 4000), ("far", 8000.0, 2048))  # larger far requests time out on the server

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


def metres_per_degree(latitude):
    """North and east metres per degree on the WGS-84 ellipsoid at a latitude."""
    s = math.sin(math.radians(latitude))
    w = math.sqrt(1.0 - WGS84_E2 * s * s)
    meridian = WGS84_A * (1.0 - WGS84_E2) / w ** 3
    prime_vertical = WGS84_A / w
    return math.radians(meridian), math.radians(prime_vertical * math.cos(math.radians(latitude)))


def tls_context():
    """Certificate verification stays on. Python from python.org on macOS ships without a CA store, so also load
    the system bundle when there is one."""
    context = ssl.create_default_context()
    if os.path.exists("/etc/ssl/cert.pem"):
        context.load_verify_locations("/etc/ssl/cert.pem")
    return context


def fetch(half_width, pixels):
    north, east = metres_per_degree(LATITUDE)
    d_lat, d_lon = half_width / north, half_width / east
    query = {
        "bbox": "%.8f,%.8f,%.8f,%.8f" % (LONGITUDE - d_lon, LATITUDE - d_lat, LONGITUDE + d_lon, LATITUDE + d_lat),
        "bboxSR": 4326, "imageSR": 4326, "size": "%d,%d" % (pixels, pixels), "format": "jpg",
        "compressionQuality": 85, "bandIds": "0,1,2", "interpolation": "RSP_BilinearInterpolation",
        # The service keeps square degrees; adjustAspectRatio=false stretches our square-in-metres box to the image.
        "adjustAspectRatio": "false", "f": "image",
    }
    request = urllib.request.Request(SERVICE + "?" + urllib.parse.urlencode(query),
                                     headers={"User-Agent": "ground-imagery-fetch"})
    for attempt in range(3):
        try:
            with urllib.request.urlopen(request, timeout=180, context=tls_context()) as response:
                data = response.read()
                kind = response.headers.get("Content-Type", "")
            break
        except urllib.error.URLError as error:  # includes HTTP 5xx from a busy server
            if attempt == 2:
                raise
            print("retrying after: %s" % error)
            time.sleep(10)
    if not data.startswith(b"\xff\xd8"):
        raise RuntimeError("the service did not return a JPEG (%s): %r" % (kind, data[:200]))
    return data


def main():
    out = os.path.join(os.getcwd(), "web", "data", "ground")
    os.makedirs(out, exist_ok=True)
    manifest = {"credit": "Imagery: USDA, USGS The National Map: Orthoimagery (NAIP)", "layers": []}
    for name, half_width, pixels in LAYERS:
        data = fetch(half_width, pixels)
        with open(os.path.join(out, name + ".jpg"), "wb") as handle:
            handle.write(data)
        manifest["layers"].append({"file": name + ".jpg", "halfWidth": half_width})
        print("%s: %.0f m square, %d px (%.2f m/px), %.1f MB" %
              (name, 2 * half_width, pixels, 2 * half_width / pixels, len(data) / 1e6))
    with open(os.path.join(out, "ground.json"), "w", newline="\n") as handle:
        json.dump(manifest, handle, indent=2)
        handle.write("\n")


if __name__ == "__main__":
    sys.exit(main())
