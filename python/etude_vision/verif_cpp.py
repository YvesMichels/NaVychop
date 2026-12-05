# -*- coding: utf-8 -*-
"""
Vérification bit exacte du portage Python.

Compile VOTRE main.cpp / image_process.cpp / transformation.cpp (non modifiés) avec des
bouchons Arduino / esp_camera, leur fait traiter les mêmes images, puis compare la trame
série 0x43 (champs de mesure, hors horodatages) avec le résultat Python.

Usage :  python verif_cpp.py  DOSSIER_SOURCES_CPP  DOSSIER_IMAGES  [--max N]
Nécessite g++ (Linux, WSL ou MinGW). À relancer après toute modification du C++.
Le mode USE_GN_DIAG = 0 est testé sur une copie temporaire de main.cpp.
"""

import argparse
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile

import numpy as np

import vision_core as vc
from etude_vision import list_images, load_gray

STUB_ARDUINO = r"""
#pragma once
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <vector>
#define OUTPUT 1
#define HIGH 1
#define LOW 0
inline void pinMode(int,int){}
inline void digitalWrite(int,int){}
inline void delay(int){}
inline unsigned long millis(){ return 0; }
inline void* ps_malloc(size_t n){ return malloc(n); }
struct SerialStub {
  std::vector<uint8_t> out;
  void begin(long){}
  void setDebugOutput(bool){}
  size_t write(uint8_t b){ out.push_back(b); return 1; }
  size_t write(const uint8_t* p, size_t n){ out.insert(out.end(), p, p+n); return n; }
};
extern SerialStub Serial;
"""

STUB_CAMERA = r"""
#pragma once
#include <stdint.h>
#include <stddef.h>
#define ESP_OK 0
#define LEDC_CHANNEL_0 0
#define LEDC_TIMER_0 0
#define PIXFORMAT_GRAYSCALE 0
#define FRAMESIZE_QVGA 0
typedef struct { uint8_t* buf; size_t len; } camera_fb_t;
typedef struct { int aec_value; int agc_gain; int ae_level; } camera_status_t;
typedef struct { camera_status_t status; } sensor_t;
typedef struct {
  int ledc_channel, ledc_timer, pin_d0, pin_d1, pin_d2, pin_d3, pin_d4, pin_d5, pin_d6, pin_d7,
      pin_xclk, pin_pclk, pin_vsync, pin_href, pin_sccb_sda, pin_sccb_scl, pin_pwdn, pin_reset,
      xclk_freq_hz, pixel_format, frame_size, jpeg_quality, fb_count;
} camera_config_t;
int esp_camera_init(const camera_config_t*);
camera_fb_t* esp_camera_fb_get();
void esp_camera_fb_return(camera_fb_t*);
sensor_t* esp_camera_sensor_get();
"""

HARNESS = r"""
#include <Arduino.h>
#include "esp_camera.h"
SerialStub Serial;
static uint8_t frame[320*240];
static camera_fb_t fbs = { frame, sizeof(frame) };
static sensor_t sens = { {0,0,0} };
int esp_camera_init(const camera_config_t*){ return ESP_OK; }
camera_fb_t* esp_camera_fb_get(){ return &fbs; }
void esp_camera_fb_return(camera_fb_t*){}
sensor_t* esp_camera_sensor_get(){ return &sens; }
void gaussian_dual_core_init(){}
void setup(); void loop();
int main(){
  setup();
  while (fread(frame, 1, sizeof(frame), stdin) == sizeof(frame)) {
    Serial.out.clear();
    loop();
    uint32_t n = Serial.out.size();
    fwrite(&n, 4, 1, stdout);
    fwrite(Serial.out.data(), 1, n, stdout);
  }
  return 0;
}
"""

SOURCES = ["main.cpp", "image_process.cpp", "image_process.h", "transformation.cpp",
           "transformation.h", "gaussian_dual_core.h"]


def build(src_dir, work, use_gn):
    d = os.path.join(work, "gn" if use_gn else "signe")
    os.makedirs(d)
    for f in SOURCES:
        shutil.copy(os.path.join(src_dir, f), d)
    if not use_gn:
        path = os.path.join(d, "main.cpp")
        txt = open(path, encoding="utf-8").read()
        txt = txt.replace("#define USE_GN_DIAG 1", "#define USE_GN_DIAG 0")
        open(path, "w", encoding="utf-8").write(txt)
    for name, content in [("Arduino.h", STUB_ARDUINO), ("esp_camera.h", STUB_CAMERA),
                          ("verification.h", "#pragma once\n"), ("harness.cpp", HARNESS)]:
        open(os.path.join(d, name), "w").write(content)
    exe = os.path.join(d, "vision.exe")
    subprocess.run(["g++", "-O2", "-fwrapv", "-I", d, "-o", exe,
                    os.path.join(d, "main.cpp"), os.path.join(d, "image_process.cpp"),
                    os.path.join(d, "transformation.cpp"), os.path.join(d, "harness.cpp")],
                   check=True)
    return exe


def run_cpp(exe, images):
    out = subprocess.run([exe], input=b"".join(i.tobytes() for i in images),
                         stdout=subprocess.PIPE, check=True).stdout
    frames, pos = [], 0
    while pos < len(out):
        n = struct.unpack_from("<I", out, pos)[0]
        frames.append(out[pos + 4:pos + 4 + n])
        pos += 4 + n
    return frames


def decode_v2(b):
    keys = ("theta", "tx", "ty", "frame_id", "t_capture", "div", "flags", "n_iter", "uniq_q8",
            "cost_norm_q8", "gain_q8", "h_tx", "h_ty", "n_valid")
    vals = struct.unpack_from("<hhhHIhBBHHhHHH", b, 5)
    d = dict(zip(keys, vals))
    del d["t_capture"]
    return d


def compare(src_dir, images, names, use_gn, work, skip_first=False):
    frames = run_cpp(build(src_dir, work, use_gn), images)
    mod = vc.VisionModule(use_gn)
    bad = 0
    for k, (img, b) in enumerate(zip(images, frames)):
        r = mod.process(img)
        if use_gn:
            cpp = decode_v2(b)
            py = vc.frame_v2_fields(r)
        else:  # trame 0x42 : theta, tx, ty
            cpp = dict(zip(("theta", "tx", "ty"), struct.unpack_from("<hhh", b, 5)))
            p = r["p_full"]
            py = {n: ((v + 0x8000) & 0xFFFF) - 0x8000
                  for n, v in (("theta", p.theta), ("tx", p.tx >> 8), ("ty", p.ty >> 8))}
        diff = {key: (cpp[key], py[key]) for key in cpp if cpp[key] != py[key]}
        if diff:
            bad += 1
            if bad <= 5:
                print(f"  ÉCART {names[k]} (C++, Python) : {diff}")
    mode = "Gauss-Newton" if use_gn else "descente par le signe"
    print(f"[{mode}] {len(frames)} images comparées, {bad} différente(s)")
    return bad


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sources")
    ap.add_argument("images")
    ap.add_argument("--max", type=int, default=300)
    a = ap.parse_args()
    if shutil.which("g++") is None:
        sys.exit("g++ introuvable : cette vérification est facultative, l'étude fonctionne sans.")
    files = list_images(a.images)[:a.max]
    images = [load_gray(f) for _, f in files]
    names = [os.path.basename(f) for _, f in files]
    with tempfile.TemporaryDirectory() as work:
        with open(os.path.join(a.sources, "transformation.cpp"), encoding="utf-8") as fh:
            vc.GN_FULL = bool(re.search(r"#define\s+GN_FULL\s+1", fh.read()))
        print("GN_FULL =", int(vc.GN_FULL))
        bad = compare(a.sources, images, names, True, work)
        bad += compare(a.sources, images, names, False, work)
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
