<div align="center">

# SICK TiM3xx LiDAR in Python

### A small USB driver with scan parsing, clustering and line extraction

**Phan Van Hoang Anh**<br><sub>Ho Chi Minh City University of Technology and Education (HCMUTE)</sub>

<p>
<img src="https://img.shields.io/badge/Python-3-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python: 3">
<img src="https://img.shields.io/badge/USB-pyusb-4B8BBE?style=flat-square" alt="USB: pyusb">
<img src="https://img.shields.io/badge/Sensor-SICK%20TiM3xx-00549F?style=flat-square" alt="Sensor: SICK TiM3xx">
</p>

</div>

---

<p align="center">
  <img src="1339.png" width="38%" alt="Clustered LiDAR scan">
  <img src="output_with_lines.png" width="38%" alt="Line segments fitted to a scan">
</p>
<p align="center"><sub>Left: scan points colored by cluster. Right: line segments fitted to the scan.</sub></p>

## TL;DR

Read a SICK TiM3xx scanner over USB from plain Python, without ROS or vendor software, and turn raw telegrams into points, clusters and line segments.

## Features

- **Direct USB access** through `pyusb` (vendor `0x19a2`, product `0x5001`).
- **Validated parsing** of `LMDscandata`-style replies: scale factor, start angle, angular step and `DIST1` ranges.
- **Geometry helpers** for polar-to-Cartesian conversion and scan segmentation.
- **Obstacle extraction** with DBSCAN clustering and linear regression.
- **Sector check** that divides the front view into four sections and flags those with a close return.

## Quick start

```bash
git clone https://github.com/hoanganhidi0822/Sick-TiM310-Lidar-Sensor.git
cd Sick-TiM310-Lidar-Sensor
pip install pyusb numpy matplotlib opencv-python scikit-learn
python LaserUSB.py    # live scan
python Obstacle.py    # clustering and line fitting
```

**Linux.** Allow non-root access to the scanner:

```bash
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="19a2", MODE="0666"' | sudo tee /etc/udev/rules.d/99-sick.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

**Windows.** Install a libusb-compatible driver, for example with Zadig.

## Processing pipeline

```mermaid
flowchart LR
  A[USB telegram] --> B[Parse and validate]
  B --> C[Ranges and angles]
  C --> D[Cartesian points]
  D --> E[DBSCAN clusters]
  E --> F[Line fitting]
  C --> G[Sector obstacle check]
```

## Repository structure

| Path | Purpose |
|---|---|
| `LaserUSB.py` | Driver, parser and live view |
| `Obstacle.py` | Clustering and line extraction |
| `coord_lib.py` | Coordinate conversion and segmentation |
| `test_parse.py` | Parser experiment |
| `data/`, `data1/` | Recorded scan images |
| `Part.ipt`, `Part.stl` | 3D-printable part |

## Status

A working research prototype. The driver class is duplicated between scripts, and the interface may change. Not affiliated with SICK AG.

---

<div align="center"><sub>Maintained by <a href="https://github.com/hoanganhidi0822">Phan Van Hoang Anh</a> · Questions and bug reports are welcome in Issues.</sub></div>
