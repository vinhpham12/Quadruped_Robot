#!/usr/bin/env python3
"""Serve a local 3D view that moves the servo and its passive linkage together."""

import argparse
import base64
import hashlib
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import json
import math
from pathlib import Path
import posixpath
import re
import tarfile
from tempfile import gettempdir
from urllib.parse import parse_qs, urlsplit
from urllib.request import urlopen
import xml.etree.ElementTree as ET

from sync_linkage import DEFAULT_URDF, Linkage


PACKAGES = {
    "three": ("0.179.1", "5y/elSIQbrvKOISxpwXCR4sQqHtGiOI+MKLc3SsBdDXA2hz3Mdp3X59aUp8DyybMa34aeBwbFTpdoLJaUDEWSw==",
              ("build/", "examples/jsm/")),
    "urdf-loader": ("0.13.1", "bHHoh0Yxrgrw91dPAmVnzKleA8HiVMeHy6xYqOVRw3LuZ2hDOwUiQVCbrzPZckO5S30F1Yym8zLCINN0HfcM3w==",
                    ("src/",)),
}
PAGE = Path(__file__).with_name("linkage_preview.html")
SOLVER = Path(__file__).with_name("solve_linkage.mjs")
URDF_LICENSE_URL = "https://raw.githubusercontent.com/gkjohnson/urdf-loaders/24feef2c267496d22d17bbbb5c1bf5b86dcf174f/LICENSE"
URDF_LICENSE_HASH = "12ab00e5637ce70e16be1f6693dfa5f9b7a4fe0f5f976a0329477d0c32d53e86"
IMPORT = re.compile(r"""^((?:import|export)\s+(?:[\w\s,*{}$]+?\bfrom\s+)?)(['"])([^'"\r\n]+)\2""", re.M)
IMPORTS = {
    "three": "/vendor/three/build/three.module.js",
    "three/addons/controls/OrbitControls.js": "/vendor/three/examples/jsm/controls/OrbitControls.js",
    "three/addons/loaders/STLLoader.js": "/vendor/three/examples/jsm/loaders/STLLoader.js",
    "urdf-loader": "/vendor/urdf-loader/src/URDFLoader.js",
    "quadruped-solver": "/solve_linkage.mjs",
}


def cached_download(path, url, digest, expected):
    data = path.read_bytes() if path.exists() else b""
    if digest(data).digest() == expected:
        return data
    with urlopen(url, timeout=30) as response:
        data = response.read()
    if digest(data).digest() != expected:
        raise ValueError(f"Integrity check failed for {path.name}")
    path.write_bytes(data)
    return data


def browser_modules(licenses=None):
    cache = Path(gettempdir()) / "quadruped-preview"
    cache.mkdir(exist_ok=True)
    modules = {}
    for name, (version, digest, prefixes) in PACKAGES.items():
        filename = f"{name}-{version}.tgz"
        data = cached_download(cache / filename, f"https://registry.npmjs.org/{name}/-/{filename}",
                               hashlib.sha512, base64.b64decode(digest))
        with tarfile.open(fileobj=BytesIO(data), mode="r:gz") as package:
            for item in package:
                path = item.name.removeprefix("package/")
                if licenses is not None and item.isfile() and path.upper().startswith("LICENSE"):
                    licenses[name] = package.extractfile(item).read().decode("utf-8")
                if item.isfile() and path.startswith(prefixes) and path.endswith((".js", ".module.js")):
                    modules[f"/vendor/{name}/{path}"] = package.extractfile(item).read()
    if licenses is not None and "urdf-loader" not in licenses:
        # Version 0.13.1 ships without LICENSE in the npm archive.
        license_data = cached_download(cache / "urdf-loader-0.13.1-LICENSE", URDF_LICENSE_URL,
                                       hashlib.sha256, bytes.fromhex(URDF_LICENSE_HASH))
        licenses["urdf-loader"] = license_data.decode("utf-8")
    return modules


def encode(data):
    return base64.b64encode(data).decode("ascii")


def script_json(value):
    return json.dumps(value, ensure_ascii=True, separators=(",", ":")).replace("<", "\\u003c")


def offline_imports(modules):
    # Imports inside data URLs need bare names resolved by the document's import map.
    imports = {}
    aliases = {path: name for name, path in IMPORTS.items()}

    def embed(path):
        name = aliases.get(path, "quadruped" + path)
        if name in imports:
            return name
        imports[name] = None

        def rewrite(match):
            prefix, quote, specifier = match.groups()
            if specifier.startswith("."):
                dependency = posixpath.normpath(posixpath.join(posixpath.dirname(path), specifier))
            elif specifier.startswith(("three/examples/jsm/", "three/addons/")):
                relative = specifier.removeprefix("three/examples/jsm/").removeprefix("three/addons/")
                dependency = "/vendor/three/examples/jsm/" + relative
            else:
                dependency = IMPORTS[specifier]
            return f"{prefix}{quote}{embed(dependency)}{quote}"

        source = IMPORT.sub(rewrite, modules[path].decode("utf-8"))
        imports[name] = "data:text/javascript;base64," + encode(source.encode("utf-8"))
        return name

    for path in IMPORTS.values():
        embed(path)
    return imports


def angle_bounds(linkage, names):
    return {name: [float(linkage.joints[name].find("limit").get(edge)) for edge in ("lower", "upper")]
            for name in names}


def export_html(model_path, output):
    model = model_path.read_text(encoding="utf-8")
    robot = ET.fromstring(model)
    linkage = Linkage(robot)
    mesh_paths = {node.get("filename") for node in robot.findall(".//mesh")}
    meshes = {}
    for filename in sorted(mesh_paths):
        package = "package://URDF_1/"
        if not filename.startswith(package):
            raise ValueError(f"Unknown mesh package: {filename}")
        relative = filename.removeprefix(package)
        path = model_path.parent.parent / relative
        meshes[f"/model/{relative}"] = encode(path.read_bytes())
    data = {
        "urdf": model,
        "meshes": meshes,
        "legs": {leg: {"pins": pins, "servoSign": linkage.servo_signs[leg]} for leg, pins in linkage.pins.items()},
        "bounds": angle_bounds(linkage, linkage.solve({})),
        "actuators": linkage.inputs,
    }
    licenses = {}
    modules = browser_modules(licenses)
    modules["/solve_linkage.mjs"] = SOLVER.read_bytes()
    imports = offline_imports(modules)
    page = PAGE.read_text(encoding="utf-8")
    page = re.sub(r'<script type="importmap">.*?</script>',
                  lambda _: f'<script type="importmap">{script_json({"imports": imports})}</script>', page,
                  count=1, flags=re.S)
    marker = '<script type="application/json" id="offline-model"></script>'
    payload = f'<script type="application/json" id="offline-model">{script_json(data)}</script>'
    payload += '\n<!-- The bundled modules use rewritten import paths for loading from this file. -->'
    payload += f'\n<script type="application/json" id="third-party-licenses">{script_json(licenses)}</script>'
    with output.open("w", encoding="utf-8", newline="\n") as target:
        target.write(page.replace(marker, payload, 1))


def create_server(port, model_path):
    model = model_path.read_bytes()
    linkage = Linkage(ET.fromstring(model))
    limits = {
        name: [math.degrees(float(linkage.joints[name].find("limit").get(edge))) for edge in ("lower", "upper")]
        for name in linkage.inputs
    }
    page = PAGE.read_bytes()
    meshes = model_path.parent.parent / "meshes" / "cad_linkage"
    geometry = {f"/model/meshes/cad_linkage/{path.name}": path for path in meshes.glob("*.stl")}
    modules = browser_modules()
    modules["/solve_linkage.mjs"] = SOLVER.read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def response(self, code, content, mime):
            self.send_response(code)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(content)))
            if mime.startswith(("text/html", "text/xml", "application/json")):
                self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(content)

        def send_json(self, code, value):
            self.response(code, json.dumps(value).encode("utf-8"), "application/json; charset=utf-8")

        def do_GET(self):
            request = urlsplit(self.path)
            path = request.path
            if path == "/":
                self.response(HTTPStatus.OK, page, "text/html; charset=utf-8")
            elif path == "/api/limits":
                self.send_json(HTTPStatus.OK, limits)
            elif path == "/api/pose":
                try:
                    query = parse_qs(request.query, keep_blank_values=True, max_num_fields=len(limits))
                    if any(len(values) != 1 for values in query.values()):
                        raise ValueError("Each actuator needs exactly one angle")
                    commands = {name: math.radians(float(values[0])) for name, values in query.items()}
                    angles = linkage.solve(commands)
                except ValueError as error:
                    self.send_json(HTTPStatus.BAD_REQUEST, {"error": str(error)})
                else:
                    self.send_json(HTTPStatus.OK, angles)
            elif path == "/model/urdf/quadruped_cad.urdf":
                self.response(HTTPStatus.OK, model, "text/xml; charset=utf-8")
            elif path in geometry:
                self.response(HTTPStatus.OK, geometry[path].read_bytes(), "model/stl")
            elif path in modules:
                self.response(HTTPStatus.OK, modules[path], "text/javascript; charset=utf-8")
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

    return ThreadingHTTPServer(("127.0.0.1", port), Handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--export", type=Path, metavar="HTML", help="Write a standalone HTML viewer")
    args = parser.parse_args()
    if args.export:
        export_html(DEFAULT_URDF, args.export)
        print(args.export.resolve())
        return
    with create_server(args.port, DEFAULT_URDF) as server:
        print(f"http://127.0.0.1:{server.server_port}/", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            return


if __name__ == "__main__":
    main()
