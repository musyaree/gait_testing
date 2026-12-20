# Rekaman perilaku (golden)

Alat manual untuk membuktikan bahwa sebuah refactor **tidak mengubah perilaku** `hokou`. Alat ini
tidak ikut `colcon test`.

`record` menjalankan `WalkEngine` dengan `GaitPlanner` dan PlaCo asli selama 2400 tick (±19 detik)
dalam skenario tetap, lalu mencetak semua keluaran setiap tick: status, sudut servo, odometri, dan
penanda. Skenarionya:
- berdiri dari sudut servo sekarang, dengan satu servo yang tidak pernah melapor;
- jalan sambil berbelok, lalu ganti perintah;
- berhenti, lalu jalan lagi sebelum berhentinya selesai;
- berhenti total, IMU hilang;
- action, lalu berdiri lagi dari sudut servo sekarang.

## Cara pakai

```bash
cd ~/ichiro-ws
colcon build --packages-select hokou
src/hokou/test/golden/record.sh /tmp/before.txt

# ubah kode, lalu
colcon build --packages-select hokou
src/hokou/test/golden/record.sh /tmp/after.txt

src/hokou/test/golden/compare.py /tmp/before.txt /tmp/after.txt
```

`compare.py` keluar dengan kode 0 hanya bila kedua rekaman identik. Bila berbeda, ia menyebut tick
pertama yang statusnya berbeda, atau selisih angka terbesar.

## Catatan

- `record.sh` merekam `hokou` yang **ter-install**, jadi `colcon build` dulu setiap selesai mengubah kode.
- Config bawaan adalah `configuration/umaru/hokou/`. Folder lain bisa diberikan sebagai argumen kedua.
  Kedua rekaman harus memakai config yang sama.
- Hanya berguna untuk perubahan yang **seharusnya tidak** mengubah perilaku, misalnya ganti nama atau
  pindah kode. Perubahan gait yang disengaja pasti menghasilkan rekaman berbeda.
- Hasil build alat ada di `build/hokou_golden/`.
