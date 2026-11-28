# Folder `tools/` — Utilitas Digitalisasi Koordinat Arena

Folder ini menyediakan alat bantu pra-pemrosesan untuk mengekstrak koordinat lintasan arena dari gambar referensi.

| Berkas | Kegunaan |
| :--- | :--- |
| [`digitize_field.py`](digitize_field.py) | Membaca gambar peta lintasan di `docs/reference/`, mengekstrak garis jalur hitam (*thresholding* + *skeletonization*), mengukur posisi bola gerbang/kotak/*dock*, lalu membangkitkan berkas konfigurasi `src/project1_sim/config/field.yaml` dalam koordinat `30 × 30` satuan gambar. |
