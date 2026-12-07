# Gripper SO101 đồng trục với cánh tay Unitree R1

Bàn tay R1 (`right_wrist_roll_link.STL`) là một nắm đấm có **lỗ trụ xuyên Ø30 mm**.
Một **khung chữ U** ôm lấy nắm tay, có tay cầm cắm vào lỗ đó.
Gripper SO101 bắt vào mặt trước của khung và **chĩa thẳng ra trước theo cẳng tay**.
Điểm hai mũi kẹp chạm nhau nằm đúng trên trục cánh tay (trục khớp xoay cổ tay).

![Lắp ráp](output/assembly_preview.png)

## Chống xoay quanh lỗ tay cầm (bản v3)

Lỗ tròn không tự giữ được góc, nên khung được khóa bằng hai cách:

1. **Khuôn ôm.** Mặt trong của khung trên, tấm trước và tấm dưới được khoét theo đúng hình nắm tay R1, lấy từ file STL.
   Khe hở là 0.4 mm theo phương đứng và 0.8 mm theo phương ngang.
   Nắm tay có các bậc 6–9 mm ở mặt trên và mặt dưới, và các đốt ngón tay cong lồi ở mặt trước. Khuôn ăn khớp vào những chỗ đó.
   Kết quả kiểm tra trên mô hình: khung chỉ rơ khoảng ±1.5°. Xoay quá 2° là khung chạm vào tay.
2. **Đuôi và yên ôm cẳng tay.** Từ khung có một đuôi kéo ra sau, kết thúc bằng một yên ôm nửa trên cẳng tay (đoạn x = 45–65 mm).
   Siết yên bằng **đai cổ dê hoặc dây velcro** đặt trong rãnh của yên. Yên nằm cách trục tay cầm khoảng 55 mm, nên lực đai nhỏ cũng khử được phần rơ còn lại.

Toàn bộ khung trên được lắp **từ trên xuống**, tấm dưới lắp **từ dưới lên**. Hình dạng khuôn được tạo sao cho trượt vào được theo đúng hướng đó.

## File (thư mục `output/`)

| File | Dùng để |
|---|---|
| `r1_fit_test_plug.stl` | Gồm 3 bậc Ø28.8 / 29.2 / 29.6 để chọn đường kính tay cầm (`HANDLE_D`). |
| `r1_u_bracket.stl` | Khung trên, in liền một khối: tấm trên + vành ôm + tay cầm + tấm trước + đuôi + yên cổ tay. Follower SO101 bắt vào mặt trước bằng 4 vít M3. |
| `r1_u_bracket_with_so101_jaw_onepiece.stl` | Phương án khác: khung trên in liền với hàm cố định SO101. |
| `r1_u_bottom_plate.stl` | Tấm dưới, mặt trong ôm theo đáy nắm tay. |
| `assembly_preview.stl` / `.png` | Chỉ để xem, không in. |

Phần còn lại lấy nguyên từ SO101: `moving_jaw_so101_v1.stl`, motor STS3215 và vít của motor.

## Vật tư
- 1 bu lông M5×25 và 1 đai ốc M5 (khóa tay cầm)
- 2 vít M4×16 tự ren (tấm dưới vào chân tấm trước)
- 4 vít M3×10 tự ren (follower vào khung; bản liền khối không cần)
- **1 đai cổ dê inox, loại ôm được Ø60–80 mm, bản rộng ≤ 13 mm, hoặc 1 dây velcro rộng ≤ 13 mm** (ôm yên vào cẳng tay)
- (Tùy chọn) Băng keo xốp mỏng hoặc cao su 0.5–1 mm, dán vào lòng khuôn nếu khuôn hơi lỏng so với tay thật

## Lắp
1. Luồn đai ốc M5 vào rãnh ngang trong tay cầm.
2. Lắp gripper SO101 vào mặt trước khung: motor, hàm di động, rồi 4 vít M3.
3. Hạ khung từ trên xuống: tay cầm vào lỗ nắm tay, yên đặt lên cẳng tay. Lòng khuôn phải ăn khớp vào nắm tay.
4. Áp tấm dưới vào từ phía ngón út. Siết bu lông M5, rồi siết 2 vít M4.
5. Quàng đai cổ dê (hoặc velcro) vào rãnh trên yên, vòng qua dưới cẳng tay, rồi siết.

## In
- **Khung trên:** úp ngược, tức là mặt trên phẳng của khung nằm xuống bàn in. Khi đó lòng khuôn quay lên trên, tay cầm và tấm trước dựng đứng, nên phần lớn không cần support.
  Riêng hai cánh cong của yên cổ tay có thể cần support (chọn "touching buildplate").
  Vật liệu PETG hoặc PLA+, 4–5 lớp vỏ, infill 40% trở lên.
- **Tấm dưới:** đặt mặt phẳng xuống bàn in, lòng khuôn quay lên.
- Chỉnh thông số trong phần `THAM SỐ THIẾT KẾ` của `make_r1_gripper.py`, rồi chạy lại 2 lệnh dưới. `check_fit.py` kiểm tra khung có lấn vào tay không và thử xoay khung để xem khuôn có khóa không.

```powershell
python make_r1_gripper.py
```

```powershell
python check_fit.py
```

Các tham số hay chỉnh:
- `HANDLE_D`: đường kính tay cầm.
- `CLEAR_Z`, `CLEAR_XY`: độ chặt của khuôn ôm.
- `TOP_LIP_Z`, `BOT_LIP_Z`: vành ôm sâu bao nhiêu.
- `SADDLE_X0`, `SADDLE_X1`: vị trí yên trên cẳng tay.
- `TIP_SHIFT_Z`: dịch điểm mũi kẹp lên hoặc xuống so với trục.

## Lưu ý
- Khuôn ôm được tạo từ STL của URDF. Đây là lưới hiển thị, có thể lệch so với tay thật khoảng 0.5–1 mm.
  - Nếu khung không hạ xuống được: tăng `CLEAR_Z` hoặc `CLEAR_XY` thêm 0.3–0.5 mm.
  - Nếu khuôn lỏng: dán băng xốp mỏng vào lòng khuôn, đai cổ tay sẽ ép chặt lại.
- Trục cánh tay được lấy là trục X của link (trục khớp wrist roll).
- Vị trí mũi kẹp tính theo **hàm cố định**, tức là điểm hàm di động chạm vào khi đóng hẳn.
  Nếu muốn tâm vật dày 20 mm nằm đúng trục, đặt `TIP_SHIFT_Z = -10`.
- Hàm di động và motor không được mô phỏng (vì không có URDF của SO101). Chúng giữ nguyên vị trí tương đối với follower như trên SO101 gốc.

## Bản v4 (sơ bộ): cắm thẳng vào cổ tay R1 bằng cổ có gân

Nắm tay R1 tháo ra được. Nó có một **cổ 5 gân** cắm vào vỏ đầu cẳng tay. Vỏ này gồm 2 nửa, có gân răng lược ăn vào rãnh của cổ.
Bản v4 thay nắm tay bằng một chi tiết gồm: cổ có gân, mặt bích vai và đế bắt follower SO101. Không cần khuôn ôm hay đai.

Chạy lệnh dưới để tạo file vào `output/v4_spigot/`:

```powershell
python make_r1_spigot_gripper.py
```

| File | Dùng để |
|---|---|
| `fit_test_spigot_1_D23.6.stl`, `_2_D24.0`, `_3_D24.4` | **In trước.** Chỉ có cổ gân và tấm vai mỏng, dùng để thử độ khít trong cẳng tay. Số rãnh khắc trên tấm (1, 2, 3) cho biết đó là mẫu nào. |
| `r1_spigot_mount.stl` | Chi tiết chính. Follower SO101 bắt vào đây bằng 4 vít M3. |
| `r1_spigot_mount_with_so101_jaw_onepiece.stl` | Phương án in liền với hàm cố định SO101. |
| `preview_assembly.stl`, `preview.png` | Chỉ để xem. |

Nguồn của các số đo:
- **Đo bằng thước kẹp:** gân dày 3 mm, gân cao 1.7 mm (đáy rãnh Ø20.6), rãnh rộng 2 mm, bước 5 mm.
- **Lấy từ STL:** Ø24.0, tâm cổ (y, z) = (−2.41, 0.53), cổ dài 27 mm (x = 42…69).
- **Ước lượng, cần đo lại:** 2 vít đầu cổ (M4, cách nhau 7.6 mm theo trục Z).

Mũi hàm cố định nằm trên trục tay, cách đầu cổ 139 mm (x = 181 mm trong hệ link).
