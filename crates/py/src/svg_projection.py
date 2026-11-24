"""Load and write drawn character pages: the labelled, flat-colour SVG subset.

A page is an ordinary drawing. Parts are paths with an id; `data-bind` names the
joint (or a space-separated joint chain) they hang on and is inherited from
enclosing groups, as is `data-layer`. Document order is draw order. Circles
with `data-joint` mark joints; circles with `data-mark` and `data-of` name a
place on a part's outline that corresponds between pages.
"""
import json
import math
import re
import xml.etree.ElementTree as ET
from mavian import Contour, Path, Projection

NUMBER = re.compile(r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?")
IDENTITY = (1, 0, 0, 1, 0, 0)
LEGACY = ("end", "orient", "frame", "covered-by", "clip-to-frame", "view-joint")


class Scanner:
    def __init__(self, text):
        self.text, self.pos = text, 0

    def peek(self):
        while self.pos < len(self.text) and self.text[self.pos] in " \t\r\n,":
            self.pos += 1
        return self.text[self.pos:self.pos+1]

    def number(self):
        self.peek()
        match = NUMBER.match(self.text, self.pos)
        if not match:
            raise ValueError(f"expected a number at offset {self.pos}")
        self.pos = match.end()
        value = float(match[0])
        if not math.isfinite(value):
            raise ValueError("SVG numbers must be finite")
        return value

    def flag(self):
        value = self.peek()
        if value not in ("0", "1"):
            raise ValueError("arc flags must be 0 or 1")
        self.pos += 1
        return int(value)


def numbers(text):
    scanner, result = Scanner(text), []
    while scanner.peek():
        result.append(scanner.number())
    return result


def multiply(a, b):
    return (a[0]*b[0]+a[2]*b[1], a[1]*b[0]+a[3]*b[1],
            a[0]*b[2]+a[2]*b[3], a[1]*b[2]+a[3]*b[3],
            a[0]*b[4]+a[2]*b[5]+a[4], a[1]*b[4]+a[3]*b[5]+a[5])


def transform(text):
    matrix, pos = IDENTITY, 0
    pattern = re.compile(r"\s*([A-Za-z]+)\s*\(([^)]*)\)\s*,?")
    while text[pos:].strip():
        match = pattern.match(text, pos)
        if not match:
            raise ValueError("invalid SVG transform list")
        name, v = match[1], numbers(match[2])
        if name == "matrix" and len(v) == 6:
            local = tuple(v)
        elif name == "translate" and len(v) in (1, 2):
            local = (1, 0, 0, 1, v[0], v[1] if len(v) == 2 else 0)
        elif name == "scale" and len(v) in (1, 2):
            local = (v[0], 0, 0, v[-1], 0, 0)
        elif name == "rotate" and len(v) in (1, 3):
            c, s = math.cos(math.radians(v[0])), math.sin(math.radians(v[0]))
            local = (c, s, -s, c, 0, 0)
            if len(v) == 3:
                local = multiply(multiply((1, 0, 0, 1, v[1], v[2]), local), (1, 0, 0, 1, -v[1], -v[2]))
        elif name in ("skewX", "skewY") and len(v) == 1:
            t = math.tan(math.radians(v[0]))
            local = (1, 0, t, 1, 0, 0) if name == "skewX" else (1, t, 0, 1, 0, 0)
        else:
            raise ValueError(f"unsupported transform {name} or wrong argument count")
        matrix, pos = multiply(matrix, local), match.end()
    return matrix


def arc(start, end, rx, ry, rotation, large, sweep):
    if min(rx, ry) < 0:
        raise ValueError("arc radii must be nonnegative")
    if start == end:
        return []
    if rx == 0 or ry == 0:
        return [("L", end)]
    c, s = math.cos(math.radians(rotation)), math.sin(math.radians(rotation))
    dx, dy = (start[0]-end[0])/2, (start[1]-end[1])/2
    x, y = c*dx+s*dy, -s*dx+c*dy
    correction = x*x/(rx*rx)+y*y/(ry*ry)
    if correction > 1:
        rx, ry = rx*math.sqrt(correction), ry*math.sqrt(correction)
    denominator = rx*rx*y*y+ry*ry*x*x
    factor = math.sqrt(max(0, (rx*rx*ry*ry-denominator)/denominator))
    if large == sweep:
        factor = -factor
    cx, cy = factor*rx*y/ry, -factor*ry*x/rx
    centre = (c*cx-s*cy+(start[0]+end[0])/2, s*cx+c*cy+(start[1]+end[1])/2)
    a = math.atan2((y-cy)/ry, (x-cx)/rx)
    b = math.atan2((-y-cy)/ry, (-x-cx)/rx)
    delta = (b-a) % (2*math.pi)
    if not sweep and delta > 0:
        delta -= 2*math.pi
    count = max(1, math.ceil(abs(delta)/(math.pi/2)))

    def point(t):
        return (centre[0]+c*rx*math.cos(t)-s*ry*math.sin(t), centre[1]+s*rx*math.cos(t)+c*ry*math.sin(t))

    def derivative(t):
        return (-c*rx*math.sin(t)-s*ry*math.cos(t), -s*rx*math.sin(t)+c*ry*math.cos(t))

    result = []
    for i in range(count):
        t, z = a+delta*i/count, a+delta*(i+1)/count
        k = 4/3*math.tan((z-t)/4)
        p, q, u, v = point(t), point(z), derivative(t), derivative(z)
        result.append(("C", (p[0]+k*u[0], p[1]+k*u[1]), (q[0]-k*v[0], q[1]-k*v[1]), end if i+1 == count else q))
    return result


def path_commands(text):
    scanner, result, current, start = Scanner(text), [], (0, 0), None
    command, previous, cubic, quadratic = None, None, None, None
    while scanner.peek():
        if scanner.peek().isalpha():
            command = scanner.peek()
            scanner.pos += 1
        if command is None or command.upper() not in "MLHVCSQTAZ":
            raise ValueError("invalid or unsupported path command")
        op, relative = command.upper(), command.islower()
        if start is None and op != "M":
            raise ValueError("a path must begin with moveto")

        def point():
            x, y = scanner.number(), scanner.number()
            return (x+current[0], y+current[1]) if relative else (x, y)

        if op == "M":
            if start is not None:
                raise ValueError("compound paths are unsupported; split subpaths into named parts")
            current = start = point()
            result.append(("M", current))
            command = "l" if relative else "L"
        elif op == "Z":
            result.append(("Z",))
            if scanner.peek():
                raise ValueError("compound paths are unsupported; close must end the part")
            break
        elif op in ("L", "H", "V"):
            if op == "L":
                end = point()
            else:
                value = scanner.number()
                end = (value+(current[0] if relative else 0), current[1]) if op == "H" else (current[0], value+(current[1] if relative else 0))
            result.append(("L", end))
            current = end
        elif op in ("C", "S"):
            a = point() if op == "C" else ((2*current[0]-cubic[0], 2*current[1]-cubic[1]) if previous in ("C", "S") else current)
            b, end = point(), point()
            result.append(("C", a, b, end))
            current, cubic = end, b
        elif op in ("Q", "T"):
            q = point() if op == "Q" else ((2*current[0]-quadratic[0], 2*current[1]-quadratic[1]) if previous in ("Q", "T") else current)
            end = point()
            a = tuple(current[i]+2/3*(q[i]-current[i]) for i in range(2))
            b = tuple(end[i]+2/3*(q[i]-end[i]) for i in range(2))
            result.append(("C", a, b, end))
            current, quadratic = end, q
        else:
            rx, ry, rotation = scanner.number(), scanner.number(), scanner.number()
            large, sweep = scanner.flag(), scanner.flag()
            end = point()
            result.extend(arc(current, end, rx, ry, rotation, large, sweep))
            current = end
        previous = op
    return result


def shape(node, tag):
    def number(name, default="0"):
        text = node.get(name, default)
        if not NUMBER.fullmatch(text.strip()):
            raise ValueError(f"{name} must use numeric SVG user units")
        return float(text)

    if tag == "path":
        return path_commands(node.get("d", ""))
    if tag in ("polygon", "polyline"):
        v = numbers(node.get("points", ""))
        if len(v) < 4 or len(v) % 2:
            raise ValueError("points require coordinate pairs")
        points = list(zip(v[::2], v[1::2]))
        return [("M", points[0])]+[("L", p) for p in points[1:]]+([("Z",)] if tag == "polygon" else [])
    if tag == "line":
        return [("M", (number("x1"), number("y1"))), ("L", (number("x2"), number("y2")))]
    if tag == "rect":
        if number("rx") or number("ry"):
            raise ValueError("convert rounded rectangles to paths before importing")
        x, y, w, h = number("x"), number("y"), number("width"), number("height")
        if min(w, h) <= 0:
            raise ValueError("rectangle dimensions must be positive")
        return [("M", (x, y)), ("L", (x+w, y)), ("L", (x+w, y+h)), ("L", (x, y+h)), ("Z",)]
    if tag in ("circle", "ellipse"):
        x, y = number("cx"), number("cy")
        rx, ry = (number("r"), number("r")) if tag == "circle" else (number("rx"), number("ry"))
        if min(rx, ry) <= 0:
            raise ValueError("ellipse radii must be positive")
        k = .5522847498307936
        return [("M", (x+rx, y)), ("C", (x+rx, y+k*ry), (x+k*rx, y+ry), (x, y+ry)),
                ("C", (x-k*rx, y+ry), (x-rx, y+k*ry), (x-rx, y)),
                ("C", (x-rx, y-k*ry), (x-k*rx, y-ry), (x, y-ry)),
                ("C", (x+k*rx, y-ry), (x+rx, y-k*ry), (x+rx, y)), ("Z",)]
    raise ValueError(f"unsupported geometry {tag}")


def colour(value):
    value = value.strip().lower()
    if value in ("none", "paper", "ink"):
        return None if value == "none" else value
    if value in ("black", "white"):
        return "#000000" if value == "black" else "#ffffff"
    if re.fullmatch(r"#[0-9a-f]{3}", value):
        value = "#"+"".join(c*2 for c in value[1:])
    if not re.fullmatch(r"#[0-9a-f]{6}", value):
        raise ValueError("fills require opaque #RGB/#RRGGBB, black, white or none; gradients are unsupported")
    return value


def load(filename):
    try:
        root = ET.parse(filename).getroot()
        if root.tag.rsplit("}", 1)[-1] != "svg":
            raise ValueError("expected an SVG document")
        scale = float(root.get("data-mavian-scale", "0.001"))
        if not math.isfinite(scale) or scale <= 0:
            raise ValueError("data-mavian-scale must be positive and finite")
        box = numbers(root.get("viewBox", ""))
        if len(box) != 4 or min(box[2:]) <= 0:
            raise ValueError("a finite viewBox with positive width/height is required")
        origin = numbers(root.get("data-mavian-origin", f"{box[0]+box[2]/2} {box[1]+box[3]}"))
        if len(origin) != 2:
            raise ValueError("data-mavian-origin requires two SVG coordinates")
        reference_line = float(root.get("data-mavian-line-width", "0.014"))
        if not math.isfinite(reference_line) or reference_line <= 0:
            raise ValueError("data-mavian-line-width must be positive and finite")
        joints, parts, marks = {}, [], []

        def walk(node, parent, inherited, labels):
            tag = node.tag.rsplit("}", 1)[-1]
            if tag in ("defs", "metadata", "title", "desc", "namedview") or node.get("data-guide") == "true":
                return
            if tag == "style":
                raise ValueError("CSS stylesheets are unsupported; use inline styles")
            matrix = multiply(parent, transform(node.get("transform", "")))
            local = {k: v for k, v in node.attrib.items() if not k.startswith("data-")}
            for item in node.get("style", "").split(";"):
                if item.strip():
                    key, value = item.split(":", 1)
                    local[key.strip()] = value.strip()
            style = dict(inherited)
            style.update(local)
            style["__opacity__"] = inherited.get("__opacity__", 1)*float(local.get("opacity", "1"))
            style["__hidden__"] = inherited.get("__hidden__", False) or local.get("display") == "none"
            labels = dict(labels)
            for key in ("bind", "layer", "view"):
                if node.get("data-"+key) is not None:
                    labels[key] = node.get("data-"+key)
            for key in LEGACY:
                if node.get("data-"+key) is not None:
                    raise ValueError(f"{node.get('id', tag)}: data-{key} is no longer supported; "
                                     "bind a joint chain with data-bind, order parts in the document, clip with data-clip")

            def point(p):
                x = matrix[0]*p[0]+matrix[2]*p[1]+matrix[4]
                y = matrix[1]*p[0]+matrix[3]*p[1]+matrix[5]
                return ((x-origin[0])*scale, (origin[1]-y)*scale)

            centre = lambda: point((float(node.get("cx", "0")), float(node.get("cy", "0"))))
            joint = node.get("data-joint")
            if joint is not None:
                if tag != "circle" or joint in joints:
                    raise ValueError("joint marks must be uniquely named circles")
                joints[joint] = centre()
                return
            mark = node.get("data-mark")
            if mark is not None:
                if tag != "circle" or not node.get("data-of"):
                    raise ValueError("outline marks are circles with data-mark and data-of (the part's id)")
                marks.append((node.get("data-of"), mark, centre()))
                return
            if tag in ("svg", "g"):
                if tag == "svg" and node is not root:
                    raise ValueError("nested SVG viewports are unsupported")
                for child in node:
                    walk(child, matrix, style, labels)
                return
            if style["__hidden__"] or style.get("visibility") == "hidden":
                return
            name, binding = node.get("id"), labels.get("bind")
            if not name or not binding:
                raise ValueError(f"visible {tag} requires an id and a data-bind (on it or a parent group); mark guides with data-guide='true'")
            for key in ("clip-path", "mask", "filter", "stroke-dasharray", "marker-start", "marker-mid", "marker-end"):
                if style.get(key, "none") != "none":
                    raise ValueError(f"{name}: unsupported SVG {key}; use data-clip or separate parts")
            if style["__opacity__"] != 1 or any(float(style.get(key, "1")) != 1 for key in ("fill-opacity", "stroke-opacity")):
                raise ValueError(f"{name}: transparent artwork is unsupported")
            if style.get("fill-rule", "nonzero") != "nonzero":
                raise ValueError(f"{name}: only the nonzero fill rule is supported")
            commands = []
            for command in shape(node, tag):
                commands.append((command[0], [point(p) for p in command[1:]]))
            token = node.get("data-fill")
            fill = colour(token if token in ("paper", "ink") else style.get("fill", "black"))
            area_scale = abs(matrix[0]*matrix[3]-matrix[1]*matrix[2])**.5
            stroke_width = float(style.get("stroke-width", "1"))
            original_width = node.get("data-stroke-width")
            if style.get("stroke", "none") == "none":
                line = 0
            elif node.get("data-line") is not None and (original_width is None or (stroke_width == float(original_width) and scale == 1 and area_scale == 1)):
                line = float(node.get("data-line"))
            else:
                # A general affine transform scales stroke width by its area
                # scale; explicit data-line is preferred for stylized strokes.
                line = stroke_width*scale*area_scale/reference_line
            options = dict(fill=fill, line=line, depth=float(node.get("data-depth", "0")))
            if not math.isfinite(line) or not 0 <= line <= 10 or not math.isfinite(options["depth"]) or abs(options["depth"]) > 1:
                raise ValueError(f"{name}: line must be in [0,10] and depth in [-1,1] metres")
            for attribute in ("root", "clip"):
                if node.get("data-"+attribute) is not None:
                    options[attribute] = node.get("data-"+attribute)
            if node.get("data-grip") is not None:
                if node.get("data-grip") not in ("true", "false"):
                    raise ValueError(f"{name}: data-grip must be true or false")
                options["grip"] = node.get("data-grip") == "true"
            if node.get("data-anchor-depth") is not None:
                if node.get("data-anchor-depth") not in ("true", "false"):
                    raise ValueError(f"{name}: data-anchor-depth must be true or false")
                options["anchor_depth"] = node.get("data-anchor-depth") == "true"
            if node.get("data-follow") is not None:
                # "joint:radius:strength ...", radius in metres, strength 0..1
                follow = []
                for item in node.get("data-follow").split():
                    fields = item.split(":")
                    if len(fields) != 3:
                        raise ValueError(f"{name}: data-follow items are joint:radius:strength")
                    follow.append((fields[0], float(fields[1]), float(fields[2])))
                options["follow"] = follow
            for attribute in ("layer", "view"):
                if attribute in labels:
                    options[attribute] = labels[attribute]
            parts.append((name, binding.split(), commands, options))

        walk(root, IDENTITY, {}, {})
        if not parts:
            raise ValueError("SVG contains no bound drawing parts")
        names = {p[0] for p in parts}
        for of, mark, _ in marks:
            if of not in names:
                raise ValueError(f"mark '{mark}' refers to unknown part '{of}'")
        contours = []
        for name, binding, commands, options in parts:
            path = Path()
            for command, points in commands:
                if command == "M":
                    path = path.move_to(*points[0])
                elif command == "L":
                    path = path.line_to(*points[0])
                elif command == "C":
                    path = path.cubic_to(*points[0], *points[1], *points[2])
                else:
                    path = path.close()
            for of, mark, at in marks:
                if of == name:
                    path = path.mark(mark, at)
            contours.append(Contour(name, binding, path, **options))
        over = json.loads(root.get("data-over", "[]"))
        if not isinstance(over, list) or any(not isinstance(pair, list) or len(pair) != 2 or any(not isinstance(n, str) for n in pair) for pair in over):
            raise ValueError("data-over requires a JSON array of part-name pairs")
        covers = root.get("data-mavian-parts")
        if covers is not None:
            covers = covers.split()
        return Projection(joints, contours, over=[tuple(pair) for pair in over], covers=covers)
    except (ValueError, TypeError, OSError, ET.ParseError, OverflowError, ZeroDivisionError) as exc:
        raise ValueError(f"{filename}: {exc}") from exc


def write(filename, joints, parts, over, covers=None):
    points = list(joints.values())+[p for part in parts for _, coordinates in part["commands"] for p in coordinates]
    xmin, xmax = min(p[0] for p in points)-.06, max(p[0] for p in points)+.06
    ymin, ymax = min(p[1] for p in points)-.06, max(p[1] for p in points)+.06
    root = ET.Element("svg", {"xmlns":"http://www.w3.org/2000/svg", "width":"640", "height":"960",
                              "viewBox":f"{xmin} {-ymax} {xmax-xmin} {ymax-ymin}",
                              "data-mavian-scale":"1", "data-mavian-origin":"0 0", "data-mavian-line-width":"0.014",
                              "data-over":json.dumps(over, separators=(",", ":"))})
    if covers is not None:
        root.set("data-mavian-parts", " ".join(covers))
    ET.SubElement(root,"title").text = "Drawn character page"
    for part in parts:
        token = part["fill"]
        fill = {None:"none", "paper":"#f4f0e6", "ink":"#30343a"}.get(token,token)
        commands = []
        for command, coordinates in part["commands"]:
            commands.append(command+" ".join(f"{p[0]!r} {-p[1]!r}" for p in coordinates))
        attributes = {"id":part["name"], "data-bind":" ".join(part["bind"]), "d":" ".join(commands),
                      "fill":fill,
                      "stroke":"#30343a" if part["line"] else "none", "stroke-width":repr(.014*part["line"]),
                      "stroke-linejoin":"round", "stroke-linecap":"round", "data-line":repr(part["line"])}
        attributes["data-stroke-width"] = attributes["stroke-width"]
        if part["depth"]:
            attributes["data-depth"] = repr(part["depth"])
        if token in ("paper", "ink"):
            attributes["data-fill"] = token
        if part["grip"]:
            attributes["data-grip"] = "true"
        if part.get("anchor_depth"):
            attributes["data-anchor-depth"] = "true"
        if part.get("follow"):
            attributes["data-follow"] = " ".join(f"{j}:{r!r}:{s!r}" for j, r, s in part["follow"])
        for key in ("layer", "root", "clip", "view"):
            if part[key] is not None:
                attributes["data-"+key] = part[key]
        ET.SubElement(root,"path",attributes)
    marks = ET.SubElement(root,"g",{"id":"outline-marks", "display":"none"})
    for part in parts:
        for name, point in part["marks"]:
            ET.SubElement(marks,"circle",{"data-mark":name, "data-of":part["name"], "cx":repr(point[0]),"cy":repr(-point[1]),"r":"0.006","fill":"#33aaff"})
    group = ET.SubElement(root,"g",{"id":"joint-marks", "display":"none"})
    for name, point in joints.items():
        ET.SubElement(group,"circle",{"data-joint":name, "cx":repr(point[0]),"cy":repr(-point[1]),"r":"0.004","fill":"#ff3399"})
    ET.indent(root)
    ET.ElementTree(root).write(filename,encoding="utf-8",xml_declaration=True)
