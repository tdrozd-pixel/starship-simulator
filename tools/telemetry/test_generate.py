"""Tests for the telemetry dictionary generator. Run: python -I tools/telemetry/test_generate.py"""

import copy
import os
import struct
import subprocess
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import generate  # noqa: E402

EXPECTED_LENGTHS = {
    "fsw_status": 20, "mission_config": 36, "navigation": 116,
    "guidance_control": 84, "actuator_feedback": 36, "gnss": 56,
    "engine_status": 72, "catch_status": 40, "catch_config": 80, "flap_status": 52,
}


def pack(d, packet_name, values):
    """Reference packer: big-endian struct bytes built from the dictionary, independent of the generator layout."""
    packet = next(p for p in d["packets"] if p["name"] == packet_name)
    return _pack_fields(d, packet["fields"], values)


def _pack_fields(d, fields, values):
    out = b""
    for f in fields:
        typ = f["type"]
        n = f.get("count", 1)
        if typ == "pad":
            out += b"\x00" * f["count"]
        elif typ.startswith("record:"):
            rec = d["records"][typ[len("record:"):]]
            for i in range(n):
                out += _pack_fields(d, rec["fields"], values[f["name"]][i])
        elif "bits" in f:
            flags = 0
            for i, b in enumerate(f["bits"]):
                flags |= (1 if values[b["name"]] else 0) << i
            out += struct.pack(">B", flags)
        else:
            fmt = ">" + generate.SCALARS[typ][3]
            v = values[f["name"]]
            for i in range(n):
                x = v[i] if "count" in f else v
                out += struct.pack(fmt, int(x) if typ[0] == "u" else float(x))
    return out


class GeneratorTests(unittest.TestCase):
    def setUp(self):
        self.d = generate.load_dictionary()

    def test_lengths_match_the_documented_contract(self):
        lay = generate.layout(self.d)
        got = {p["name"]: p["userDataLength"] for p in lay["packets"]}
        self.assertEqual(got, EXPECTED_LENGTHS)

    def test_validation_rejects_duplicate_apid(self):
        d = copy.deepcopy(self.d)
        d["packets"][1]["apid"] = d["packets"][0]["apid"]
        with self.assertRaisesRegex(generate.DictionaryError, "duplicate apid"):
            generate.validate(d)

    def test_validation_rejects_unknown_type(self):
        d = copy.deepcopy(self.d)
        d["packets"][0]["fields"][0]["type"] = "u7"
        with self.assertRaisesRegex(generate.DictionaryError, "unknown type"):
            generate.validate(d)

    def test_validation_rejects_oversized_packet(self):
        d = copy.deepcopy(self.d)
        d["packets"][0]["fields"].append({"name": "big", "type": "f64", "count": 30})  # 240 more bytes
        with self.assertRaisesRegex(generate.DictionaryError, "maximum is 244"):
            generate.validate(d)

    def test_validation_rejects_bad_pad_name_and_unknown_enum_and_record(self):
        d = copy.deepcopy(self.d)
        d["packets"][2]["fields"][7]["name"] = "spare"
        with self.assertRaisesRegex(generate.DictionaryError, "named 'pad'"):
            generate.validate(d)
        d = copy.deepcopy(self.d)
        d["packets"][0]["fields"][0]["enum"] = "nope"
        with self.assertRaisesRegex(generate.DictionaryError, "unknown enum"):
            generate.validate(d)
        d = copy.deepcopy(self.d)
        d["packets"][3]["fields"][-1]["type"] = "record:nope"
        with self.assertRaisesRegex(generate.DictionaryError, "unknown record"):
            generate.validate(d)

    def test_generation_is_deterministic(self):
        a = generate.generate_all()
        b = generate.generate_all()
        self.assertEqual(a, b)
        for text in a.values():
            self.assertNotIn("\r", text)
            self.assertIn(generate.BANNER, text.split("\n")[0])

    def test_generated_files_are_current(self):
        result = subprocess.run([sys.executable, "-I", os.path.join(generate.ROOT, "tools", "telemetry", "generate.py"),
                                 "--check"], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_reference_packer_lengths_and_bytes(self):
        d = self.d
        gnss = {"fixType": 2, "satellitesUsed": 20, "satellitesVisible": 24, "fixTime": 1.5, "latitude": 0.5,
                "longitude": -1.0, "height": 12.0, "velocity": [1, 2, 3], "horizontalSigma": 0.1, "verticalSigma": 0.2}
        data = pack(d, "gnss", gnss)
        self.assertEqual(len(data), 56)
        self.assertEqual(data[:4], bytes([2, 20, 24, 0]))
        self.assertEqual(struct.unpack(">d", data[4:12])[0], 1.5)
        self.assertEqual(struct.unpack(">f", data[48:52])[0], struct.unpack(">f", struct.pack(">f", 0.1))[0])
        status = {"mode": 3, "enginesOn": True, "navValid": False, "translating": True, "aligned": False,
                  "gnssReady": True, "gnssFixCount": 7, "cycleCount": 99, "timeInMode": 1.0, "propellant": 2.0,
                  "mass": 3.0}
        data = pack(d, "fsw_status", status)
        self.assertEqual(len(data), 20)
        self.assertEqual(data[:2], bytes([3, 1 | 4 | 16]))
        engine = {"on": True, "throttle": 0.5, "pitch": 0.1, "yaw": -0.1}
        gc = {k: 0.0 for k in ("altitudeSetpoint", "velocitySetpoint", "eastSetpoint", "northSetpoint",
                               "eastAccelCommand", "northAccelCommand")}
        gc["attitudeError"] = [0, 0, 0]
        gc["engines"] = [engine] * 3
        data = pack(d, "guidance_control", gc)
        self.assertEqual(len(data), 84)
        self.assertEqual(data[36:40], bytes([1, 0, 0, 0]))
        self.assertEqual(data[52:56], bytes([1, 0, 0, 0]))

    def test_packer_matches_generator_offsets(self):
        # Every packet's struct size equals the generator's computed length.
        lay = generate.layout(self.d)
        for p in lay["packets"]:
            fmt = ">"
            for f in p["fields"]:
                if f["type"].startswith("record:"):
                    for _ in range(f.get("count", 1)):
                        for rf in self.d["records"][f["type"][7:]]["fields"]:
                            fmt += self._fmt(rf)
                else:
                    fmt += self._fmt(f)
            self.assertEqual(struct.calcsize(fmt), p["userDataLength"], p["name"])

    # ---- limits, flat tables, hash -------------------------------------------------------------

    def _field(self, d, packet, name):
        pk = next(p for p in d["packets"] if p["name"] == packet)
        return next(f for f in pk["fields"] if f["name"] == name)

    def _with_limits(self, limits, packet="navigation", name="gnssUpdateAge"):
        d = copy.deepcopy(self.d)
        self._field(d, packet, name)["limits"] = limits
        return d

    def test_limits_valid_example_passes(self):
        generate.validate(self._with_limits({"yellow": [None, 1.0], "red": [None, 3.0], "hysteresis": 0.2,
                                             "persistence": 3, "modes": ["Ascent"], "ignore": [-1],
                                             "source": "estimate: test"}))

    def test_limits_require_source(self):
        with self.assertRaisesRegex(generate.DictionaryError, "source is required"):
            generate.validate(self._with_limits({"yellow": [None, 1.0]}))

    def test_limits_red_must_contain_yellow(self):
        for limits in ({"yellow": [None, 3.0], "red": [None, 1.0]},
                       {"yellow": [-1.0, 1.0], "red": [-0.5, 2.0]},
                       {"yellow": [None, 1.0], "red": [0.0, 3.0]}):
            limits["source"] = "estimate: test"
            with self.assertRaisesRegex(generate.DictionaryError, "red must contain"):
                generate.validate(self._with_limits(limits))

    def test_limits_hysteresis_smaller_than_yellow_width(self):
        with self.assertRaisesRegex(generate.DictionaryError, "smaller than the yellow width"):
            generate.validate(self._with_limits({"yellow": [-1.0, 1.0], "hysteresis": 2.0, "source": "estimate: test"}))

    def test_limits_mode_names_must_exist(self):
        with self.assertRaisesRegex(generate.DictionaryError, "unknown mode 'Warp'"):
            generate.validate(self._with_limits({"yellow": [None, 1.0], "modes": ["Warp"], "source": "estimate: test"}))
        with self.assertRaisesRegex(generate.DictionaryError, "unknown mode 'Warp'"):
            generate.validate(self._with_limits({"yellow": [None, 1.0], "modes": {"red": ["Warp"]},
                                                 "source": "estimate: test"}))

    def test_limits_persistence_and_unknown_keys_and_states(self):
        for limits, msg in (({"yellow": [None, 1.0], "persistence": 0, "source": "estimate: test"}, "persistence"),
                            ({"yellow": [None, 1.0], "persistence": 1001, "source": "estimate: test"}, "persistence"),
                            ({"yellow": [None, 1.0], "bogus": 1, "source": "estimate: test"}, "unknown limits keys"),
                            ({"states": {"yellow": [True]}, "source": "estimate: test"}, "enum, boolean or bit")):
            with self.assertRaisesRegex(generate.DictionaryError, msg):
                generate.validate(self._with_limits(limits))
        d = self._with_limits({"states": {"red": ["Nope"]}, "source": "estimate: test"}, "gnss", "fixType")
        with self.assertRaisesRegex(generate.DictionaryError, "unknown enum value 'Nope'"):
            generate.validate(d)

    def test_limits_on_bits_need_source(self):
        d = copy.deepcopy(self.d)
        bit = next(b for b in self._field(d, "fsw_status", "flags")["bits"] if b["name"] == "navValid")
        del bit["limits"]["source"]
        with self.assertRaisesRegex(generate.DictionaryError, "source is required"):
            generate.validate(d)

    def test_every_shipped_limit_has_a_source_and_valid_prefix(self):
        lay = generate.layout(self.d)
        tables = generate.build_tables(self.d, lay)
        self.assertGreater(len(tables["limits"]), 0)
        for lim in tables["limits"]:
            self.assertTrue(lim["source"].startswith("estimate:") or "http" in lim["source"], lim["path"])

    def test_apid_0x7ff_is_rejected(self):
        d = copy.deepcopy(self.d)
        d["packets"][0]["apid"] = 0x7FF
        with self.assertRaisesRegex(generate.DictionaryError, "reserved for idle"):
            generate.validate(d)

    def _reference_params(self):
        """Independent walk of the dictionary: (path, apid, offset, size) for every scalar and flag."""
        out = []

        def walk(prefix, fields, base, apid):
            off = base
            for f in fields:
                typ = f["type"]
                n = f.get("count", 1)
                if typ == "pad":
                    off += f["count"]
                    continue
                if typ.startswith("record:"):
                    rec = self.d["records"][typ[7:]]
                    rsize = struct.calcsize(">" + "".join(self._fmt(x) for x in rec["fields"]))
                    for k in range(n):
                        walk(f"{prefix}{f['name']}[{k}].", rec["fields"], off + k * rsize, apid)
                    off += rsize * n
                    continue
                size = struct.calcsize(">" + self._fmt(f)) // n
                if "bits" in f:
                    for b in f["bits"]:
                        out.append((f"{prefix}{f['name']}.{b['name']}", apid, off))
                else:
                    for k in range(n):
                        out.append((f"{prefix}{f['name']}" + (f"[{k}]" if "count" in f else ""), apid, off + k * size))
                off += size * n

        for p in self.d["packets"]:
            walk(f"{p['name']}.", p["fields"], 0, p["apid"])
        return out

    def test_flat_tables_count_and_offsets_match_reference_packer(self):
        lay = generate.layout(self.d)
        tables = generate.build_tables(self.d, lay)
        ref = self._reference_params()
        self.assertEqual(len(tables["params"]), len(ref))
        self.assertEqual(sum(k["paramCount"] for k in tables["packets"]), len(tables["params"]))
        self.assertEqual([(q["path"], q["apid"], q["offset"]) for q in tables["params"]], ref)
        for k in tables["packets"]:
            chunk = tables["params"][k["firstParam"]:k["firstParam"] + k["paramCount"]]
            self.assertTrue(all(q["apid"] == k["apid"] for q in chunk), k["name"])
        # Every limit index is in range and every limit is used.
        used = {q["limitIndex"] for q in tables["params"] if q["limitIndex"] >= 0}
        self.assertEqual(used, set(range(len(tables["limits"]))))
        self.assertEqual(len({q["path"] for q in tables["params"]}), len(tables["params"]))

    def test_generated_header_counts_and_js_tables(self):
        files = generate.generate_all()
        lay = generate.layout(self.d)
        tables = generate.build_tables(self.d, lay)
        hpp = files[generate.OUTPUTS["tables"]]
        self.assertIn(f"kParamCount = {len(tables['params'])};", hpp)
        self.assertIn(f"kLimitCount = {len(tables['limits'])};", hpp)
        self.assertIn(f"kDictionaryHash = 0x{generate.dictionary_hash(self.d):08X}U", hpp)
        js = files[generate.OUTPUTS["console_js"]]
        self.assertIn("export const PARAMS = [", js)
        self.assertIn("export const LIMITS = [", js)
        self.assertEqual(js.count("{path: "), len(tables["params"]) + len(tables["limits"]))
        # The console module also carries the decoders, and it is the only generated JavaScript.
        self.assertIn("export function decodeNavigation(dv)", js)
        self.assertEqual([p for p in files if p.endswith(".js")], [generate.OUTPUTS["console_js"]])
        self.assertFalse(os.path.exists(os.path.join(generate.ROOT, "web", "js", "gnc", "gncPackets.generated.js")))

    def test_hash_is_independent_of_line_endings_and_comments(self):
        path = generate.DICTIONARY_PATH
        with open(path, "rb") as fh:
            raw = fh.read()
        import json
        crlf = raw.replace(b"\r\n", b"\n").replace(b"\n", b"\r\n")
        self.assertEqual(generate.dictionary_hash(json.loads(crlf.decode("utf-8"))), generate.dictionary_hash(self.d))
        d = copy.deepcopy(self.d)
        d["_comment"] = ["changed"]
        self.assertEqual(generate.dictionary_hash(d), generate.dictionary_hash(self.d))
        d["version"] = 2
        self.assertNotEqual(generate.dictionary_hash(d), generate.dictionary_hash(self.d))
        self.assertEqual(generate.fnv1a32(b"a"), 0xE40C292C)  # published FNV-1a 32 test vector

    def test_alarm_limits_table_has_source_column(self):
        md = generate.generate_all()[generate.OUTPUTS["md"]]
        self.assertIn("## Alarm limits", md)
        self.assertIn("| Parameter | Unit | Yellow (caution) | Red (warning) | Hysteresis | Persistence | Modes | Source |", md)
        self.assertIn("The P-field is implicit by mission agreement (not transmitted)", md)

    @staticmethod
    def _fmt(f):
        if f["type"] == "pad":
            return f"{f['count']}x"
        return str(f.get("count", 1)) + generate.SCALARS[f["type"]][3]


if __name__ == "__main__":
    unittest.main()
