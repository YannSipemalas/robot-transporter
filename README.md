# robot-transporter

Monorepo proyek **robot transporter** (Tugas Praktikum Pendahuluan – Modul Version Control & CI/CD untuk Robotika).

## Struktur

```
robot-transporter/
├── hardware/                 # skematik KiCad, BOM, tautan CAD
├── firmware/                 # low level: STM32/ESP32
├── ros2_ws/src/
│   ├── robot_description/    # URDF/Xacro, mesh (LFS)
│   ├── robot_control/        # pengendali PID (Python) + unit test
│   ├── robot_navigation/     # Nav2, SLAM
│   └── robot_perception/     # deteksi objek, AI
├── docker/                   # lingkungan build reproducible
├── docs/                     # arsitektur, ADR, panduan
└── .github/workflows/        # pipeline CI/CD
```

## Menjalankan test

```bash
pip install pytest
pytest -v
```

## Konvensi commit

Menggunakan [Conventional Commits](https://www.conventionalcommits.org/): `feat:`, `fix:`, `test:`, `docs:`, `ci:`, `chore:`.
