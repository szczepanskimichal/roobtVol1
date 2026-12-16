# MINI-01 v5.3: lista do druku (dla kolegi)

**Zmiana v5.3 (11.12.2026): nadgarstek J4 kiwa góra-dół i ma przekładnię 1:3.** Jeśli część robota była już wydrukowana z v5.2, wydrukuj na nowo tylko: `forearm`, `wrist_gripper_body`, `wrist_drive_hub` (teraz koło 36T), `lid_J4_motor`, `esp_frame` oraz nową `gear_J4_pinion_12T`. Pozostałe pliki są bez zmian.

PLA, dysza 0,4 mm. Pliki w mm, ułożone jak w modelu.

**Foldery:** `0_proba` (próbny wydruk, drukuj najpierw), `1_robot` (ramię, 39 plików), `2_statyw_kamery` (statyw kamery z góry, 9 plików).
 Otwory na wtopki: M3 Ø4,0 mm, M2 Ø3,2 mm (nie rozwiercać).

## Ramię: folder `1_robot` (ok. 250 g PLA)
| Plik | Szt. | Ustawienia | Podpory |
|---|---|---|---|
| base_shell | 1 | 0,2 mm, 3 ściany, 20 % | nie (do góry dnem) |
| base_bottom | 1 | 0,2 mm, 3 ściany, 20 % | nie |
| turret | 1 | 0,2 mm, 4 ściany, 30 % | tak (drzewiaste) |
| upper_arm | 1 | 0,2 mm, 4 ściany, 30 % | tak (drzewiaste) |
| forearm | 1 | 0,2 mm, 4 ściany, 30 % | tak (drzewiaste) |
| wrist_gripper_body | 1 | 0,2 mm, 4 ściany, 30 % | tak |
| cap_J2L_drum, cap_J2R_drum, cap_J3_drum, plate_J2L_motor, plate_J2R_motor, lid_J4_motor, j1_retainer_washer, gripper_top_plate | po 1 | 0,2 mm, 3 ściany, 30 % | nie (płasko) |
| keeper_J2L_pin, keeper_J2R_pin | po 1 | 0,2 mm, 100 % | nie (płasko) |
| endstop_J1_holder, endstop_J2_holder, endstop_J4_holder | po 1 | **0,12 mm, 100 %**, sprężynka wzdłuż warstw | nie (spodem w dół) |
| gripper_rail_left, gripper_rail_right | po 1 | 0,2 mm, 100 % | nie |
| wrist_drive_hub (koło 36T nadgarstka z płytką), gear_J4_pinion_12T | po 1 | **0,12 mm, 100 %** | nie (płasko, koło w dół) |
| gear_J1_pinion_12T, gear_J2L_pinion_12T, gear_J2R_pinion_12T, gear_J3_pinion_12T, gear_J2L_12T_m1, gear_J2R_12T_m1 | po 1 | **0,12 mm, 100 %** | nie (płasko) |
| gear_J2L_36T_hub, gear_J2R_36T_hub, gear_J3_compound_24T_12T | po 1 | **0,12 mm, 100 %** | nie (duże koło w dół) |
| pin_J2_hollow_cable_axle | 1 | 0,12 mm, 100 % | nie (na stojąco) |
| pin_J3_hollow_cable_axle | 1 | 0,12 mm, 100 % | nie (kołnierzem w dół) |
| finger_left, finger_right | po 1 | 0,2 mm, 100 % | nie (wózkiem w dół) |
| esp_frame (nowa w v5.2, ramka płytki ESP32) | 1 | 0,2 mm, 3 ściany, 30 % | tak (drzewiaste), tylną płytą w dół |
| esp_clamp_left, esp_clamp_right | po 1 | 0,2 mm, 100 % | nie (płasko) |

## Statyw kamery z góry: folder `2_statyw_kamery` (ok. 220 g PLA, można drukować później)
| Plik | Szt. | Ustawienia | Podpory |
|---|---|---|---|
| cam_stand_foot | 1 | 0,2 mm, 3 ściany, 20 % | nie |
| cam_mast_1, cam_mast_2, cam_mast_3 | po 1 | 0,2 mm, 3 ściany, 15 % | nie (pionowo) |
| cam_boom_corner, cam_boom_1, cam_boom_2 | po 1 | 0,2 mm, 3 ściany, 15 % | nie (na boku) |
| cam_head_hinge, cam_tilt_plate | po 1 | 0,2 mm, 4 ściany, 40 % | tak (pod uchami) |

## Najpierw próbny wydruk: folder `0_proba` (ok. 20 g)

Koła i krańcówka z próby to te same części co w robocie. Jeśli wyjdą dobrze, nie drukuj ich drugi raz z folderu `1_robot`.
| Plik | Ustawienia | Co sprawdzamy |
|---|---|---|
| insert_test_coupon | 0,2 mm, 4 ściany, 30 %, płasko | który otwór najlepiej trzyma wtopkę M2 (3,0 / 3,2 / 3,4) i M3 (3,8 / 4,0 / 4,2) |
| gear_J2L_pinion_12T, gear_J2L_36T_hub, gear_J2L_12T_m1 | 0,12 mm, 100 % | czy koła chodzą lekko, czy sześciokąt wchodzi w 12T, czy zębnik siedzi na wałku 24BYJ48 |
| endstop_J4_holder | 0,12 mm, 100 % | czy przycisk 6×6 wchodzi w gniazdo i czy klika, gdy naciśniesz koniec sprężynki o ok. 2 mm |
