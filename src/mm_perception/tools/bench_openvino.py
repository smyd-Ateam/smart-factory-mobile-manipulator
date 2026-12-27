#!/usr/bin/env python3
"""OpenVINO 설정별 YOLO 추론 시간 비교 (ROS·Gazebo 없이 모델만).

노트북마다 CPU 구성(P코어·E코어·LP E코어)이 달라서, 같은 모델이라도 스레드 설정에 따라
추론 시간이 크게 달라질 수 있다. 여러 설정으로 같은 입력을 반복 추론해 중앙값을 비교한다.

    python3 bench_openvino.py ~/yolo_models/synth_v7_640_openvino_model
    python3 bench_openvino.py ~/yolo_models/synth_v7_640_openvino_model --runs 50 --gpu

결과의 "중앙값 ms"가 가장 작은 줄의 설정을 검출 노드에 그대로 넘기면 된다.
    ros2 launch mm_perception detector.launch.py ov_config:="INFERENCE_NUM_THREADS=4,SCHEDULING_CORE_TYPE=PCORE_ONLY"
(ov_config 문자열은 결과 표의 마지막 열을 복사)

Gazebo와 같이 돌릴 때는 Gazebo CPU 렌더링(llvmpipe)도 스레드를 쓰므로,
Gazebo를 켠 상태에서 한 번 더 돌려 보면 실제 조건에 가까운 값을 볼 수 있다.
"""
import argparse
import glob
import os
import platform
import statistics
import sys
import time

import numpy as np

# (이름, CPU config). INFERENCE_PRECISION_HINT=f32는 팀 기본값이라 모든 CPU 설정에 넣는다.
CPU_VARIANTS = [
    ("기본 (LATENCY)", {"PERFORMANCE_HINT": "LATENCY"}),
    ("스레드 4", {"PERFORMANCE_HINT": "LATENCY", "INFERENCE_NUM_THREADS": "4"}),
    ("스레드 6", {"PERFORMANCE_HINT": "LATENCY", "INFERENCE_NUM_THREADS": "6"}),
    ("스레드 8", {"PERFORMANCE_HINT": "LATENCY", "INFERENCE_NUM_THREADS": "8"}),
    ("P코어만", {"PERFORMANCE_HINT": "LATENCY", "SCHEDULING_CORE_TYPE": "PCORE_ONLY"}),
    ("P코어만 + 하이퍼스레딩 끔", {"PERFORMANCE_HINT": "LATENCY", "SCHEDULING_CORE_TYPE": "PCORE_ONLY",
                                  "ENABLE_HYPER_THREADING": "NO"}),
    ("P코어만 + 스레드 4", {"PERFORMANCE_HINT": "LATENCY", "SCHEDULING_CORE_TYPE": "PCORE_ONLY",
                            "INFERENCE_NUM_THREADS": "4"}),
]


def find_xml(path):
    path = os.path.expanduser(path)
    if path.endswith(".xml"):
        return path
    xs = sorted(glob.glob(os.path.join(path, "*.xml")))
    if not xs:
        sys.exit("[오류] OpenVINO 모델(.xml)을 못 찾았습니다: %s" % path)
    return xs[0]


def cpu_name():
    try:
        for ln in open("/proc/cpuinfo"):
            if ln.startswith("model name"):
                return ln.split(":", 1)[1].strip()
    except OSError:
        pass
    return platform.processor() or "?"


def bench(core, model, device, cfg, x, runs, warmup):
    t0 = time.perf_counter()
    compiled = core.compile_model(model, device, cfg)
    t_compile = (time.perf_counter() - t0) * 1000.0
    req = compiled.create_infer_request()
    for _ in range(warmup):
        req.infer({0: x})
    ts = []
    for _ in range(runs):
        t = time.perf_counter()
        req.infer({0: x})
        ts.append((time.perf_counter() - t) * 1000.0)
    ts.sort()
    p90 = ts[min(len(ts) - 1, int(round(0.9 * (len(ts) - 1))))]
    return statistics.median(ts), p90, t_compile


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("model", help="..._openvino_model 폴더 또는 .xml 파일")
    ap.add_argument("--runs", type=int, default=30, help="설정마다 반복 횟수 (기본 30)")
    ap.add_argument("--warmup", type=int, default=3)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--gpu", action="store_true", help="GPU·NPU가 보이면 같이 측정")
    args = ap.parse_args()

    import openvino as ov
    core = ov.Core()
    xml = find_xml(args.model)
    model = core.read_model(xml)
    x = np.random.default_rng(0).random((1, 3, args.imgsz, args.imgsz), dtype=np.float32)

    print("CPU: %s | 논리 코어 %s개 | OpenVINO %s" % (cpu_name(), os.cpu_count(), ov.__version__))
    print("사용 가능 장치: %s" % ", ".join(core.available_devices))
    print("모델: %s | 입력 %dx%d | 반복 %d회\n" % (xml, args.imgsz, args.imgsz, args.runs))

    jobs = [(name, "CPU", dict(cfg, INFERENCE_PRECISION_HINT="f32")) for name, cfg in CPU_VARIANTS]
    if args.gpu:
        for dev in core.available_devices:
            if dev.startswith("GPU") or dev.startswith("NPU"):
                jobs.append(("%s (f32)" % dev, dev, {"PERFORMANCE_HINT": "LATENCY", "INFERENCE_PRECISION_HINT": "f32"}))
                jobs.append(("%s (f16, 정확도 확인 필요)" % dev, dev, {"PERFORMANCE_HINT": "LATENCY"}))

    rows = []
    print("%-28s %10s %10s   %s" % ("설정", "중앙값 ms", "상위10% ms", "ov_config 문자열"))
    for name, dev, cfg in jobs:
        try:
            med, p90, _ = bench(core, model, dev, cfg, x, args.runs, args.warmup)
        except Exception as e:   # 이 CPU·버전에서 지원하지 않는 설정
            print("%-28s %10s %10s   (지원 안 됨: %s)" % (name, "-", "-", str(e).splitlines()[0][:60]))
            continue
        extra = ",".join("%s=%s" % (k, v) for k, v in cfg.items()
                         if k not in ("PERFORMANCE_HINT", "INFERENCE_PRECISION_HINT"))
        rows.append((med, name, dev, extra))
        print("%-28s %10.1f %10.1f   %s" % (name, med, p90, extra or "(비워 둠)"))

    if rows:
        med, name, dev, extra = min(rows)
        print("\n가장 빠른 설정: %s (%.1f ms, 약 %.1f Hz)" % (name, med, 1000.0 / med))
        if dev == "CPU":
            print('검출 노드: ros2 launch mm_perception detector.launch.py ov_config:="%s"' % extra)
        else:
            print("GPU/NPU가 가장 빨랐습니다. 검출 노드 device 파라미터는 Ultralytics 버전에 따라 "
                  "'intel:gpu' 같은 이름이 필요할 수 있어 따로 확인이 필요합니다.")


if __name__ == "__main__":
    main()
