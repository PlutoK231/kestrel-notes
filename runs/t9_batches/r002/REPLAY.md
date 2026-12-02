# Replay r002

40 cases: 0 pass; old first breach gone in 37, remains in 1; 131 NEW breaches (not in the old run).

| case | valid | result | old first breach | now | new breaches (kind, drones, t) | failed now |
|---|---|---|---|---|---|---|
| b004_s1 | yes | FAIL | separation 17 vs 22 @792 s (19.87) | gone | - | battery, ended, landed |
| b004_s10 | yes | FAIL | separation 16 vs 20 @893 s (19.6) | gone | - | battery, coverage, ended, landed |
| b004_s2 | yes | FAIL | separation _2 vs _6 @1322 s (19.84) | gone | separation 11 vs _6 @1368 s (19.87); separation 16 vs _2 @1601 s (19.98) | battery, connectivity, coverage, ended, landed, separation |
| b004_s3 | yes | FAIL | separation 16 vs 20 @893 s (19.96) | gone | - | battery, connectivity, coverage, ended, landed |
| b004_s4 | yes | FAIL | separation 23 vs _5 @1474 s (19.76) | gone | separation 12 vs _7 @1664 s (19.99); separation 13 vs 21 @1785 s (19.97); separation 10 vs 12 @1787 s (19.63) | battery, connectivity, coverage, ended, hops, landed, separation |
| b004_s6 | yes | FAIL | separation 16 vs 18 @934 s (19.9) | gone | - | battery, connectivity, coverage, ended, landed |
| b004_s9 | yes | FAIL | separation 10 vs 20 @948 s (19.76) | gone | - | battery, connectivity, coverage, ended, landed |
| b005_s1 | yes | FAIL | geofence 23 @658 s (outside geofence: (-331.6, 38.1) is 0.0 m outside the corrid) | gone | separation 13 vs 18 @1156 s (5.45) | battery, ended, landed, separation |
| b005_s10 | yes | FAIL | geofence _0 @1348 s (outside geofence: (-306.6, -51.0) is 0.1 m outside the corri) | gone | separation 11 vs 23 @1514 s (19.59); geofence 11 @1521 s (outside geofence: (-334.0, -37.0) is 0.1 m outside the corri); separation 22 vs _9 @1587 s (5.5); separation _1 vs 15 @1834 s (5.47) | battery, connectivity, coverage, ended, geofence, landed, separation |
| b005_s2 | yes | FAIL | geofence 23 @653 s (outside geofence: (-332.3, 37.9) is 0.1 m outside the corrid) | gone | - | battery, ended, hops, landed |
| b005_s3 | yes | FAIL | separation 17 vs _2 @1590 s (20.0) | gone | geofence 11 @1520 s (outside geofence: (-331.7, -38.3) is 0.1 m outside the corri); separation 11 vs 23 @1525 s (19.83); geofence 11 @1529 s (outside geofence: (-333.7, -37.1) is 0.1 m outside the corri); separation 22 vs _9 @1632 s (5.22) ... | battery, connectivity, coverage, ended, geofence, hops, landed, pads, separation |
| b005_s5 | yes | FAIL | separation 15 vs _4 @1109 s (19.99) | gone | geofence _0 @1421 s (outside geofence: (-306.3, -51.2) is 0.1 m outside the corri); separation _7 vs _9 @1574 s (5.48); separation 22 vs _9 @1608 s (5.49); separation 22 vs _7 @1613 s (5.49) | battery, connectivity, coverage, ended, geofence, landed, separation |
| b005_s7 | yes | FAIL | - | no breach before | separation 22 vs _9 @1521 s (5.44); separation 22 vs _9 @1524 s (1.83); separation _0 vs 11 @1632 s (19.58); separation _0 vs 11 @1643 s (19.96) ... | battery, connectivity, coverage, ended, hops, landed, separation |
| b005_s8 | yes | FAIL | separation 15 vs _4 @1076 s (19.96) | gone | separation 22 vs _9 @1575 s (5.46) | battery, connectivity, coverage, ended, hops, landed, separation |
| b005_s9 | yes | FAIL | separation 17 vs 19 @1765 s (5.42) | gone | separation 12 vs 17 @1585 s (19.96); separation 14 vs 23 @1652 s (20.0); separation _2 vs _8 @1825 s (20.0); separation _0 vs 12 @2225 s (5.47) ... | battery, connectivity, coverage, ended, hops, landed, pads, separation |
| b006_probe_s8 | yes | FAIL | - | no breach before | geofence _0 @1387 s (outside geofence: (-307.0, -51.0) is 0.2 m outside the corri); separation 11 vs _9 @4160 s (5.49); separation _0 vs _1 @4163 s (5.47) | battery, connectivity, coverage, ended, geofence, hops, landed, separation |
| b007_s1 | yes | FAIL | separation _0 vs 23 @684 s (19.89) | gone | separation _0 vs _4 @1184 s (5.44) | battery, ended, landed, separation, speed_cmd |
| b007_s10 | yes | FAIL | separation 22 vs _4 @683 s (19.97) | gone | separation 12 vs 19 @967 s (19.88); separation 14 vs _2 @1006 s (19.6); separation 19 vs 20 @1053 s (19.97); separation 14 vs _2 @1058 s (19.7) ... | battery, connectivity, ended, hops, landed, separation |
| b007_s2 | yes | FAIL | separation 10 vs 16 @1071 s (19.88) | gone | separation 17 vs 18 @837 s (19.9) | battery, coverage, ended, hops, landed, separation |
| b007_s3 | yes | FAIL | separation _0 vs 23 @690 s (19.78) | gone | separation _0 vs _4 @1192 s (5.48) | battery, ended, landed, separation |
| b007_s5 | yes | FAIL | separation 22 vs _4 @691 s (19.99) | REMAINS | separation 11 vs 21 @1173 s (5.47); separation 13 vs 19 @1174 s (5.48) | battery, connectivity, ended, landed, separation |
| b008_s1 | yes | FAIL | separation 14 vs 16 @840 s (19.84) | gone | - | battery, ended, landed |
| b008_s10 | yes | FAIL | separation _0 vs 23 @730 s (19.91) | gone | - | battery, ended, landed |
| b008_s2 | yes | FAIL | separation _0 vs 23 @732 s (19.94) | gone | - | battery, ended, landed |
| b008_s3 | yes | FAIL | separation _0 vs 23 @737 s (19.72) | gone | separation 18 vs 23 @792 s (19.96); separation 17 vs 18 @814 s (19.99) | battery, connectivity, ended, hops, landed, separation |
| b008_s6 | yes | FAIL | geofence 18 @764 s (outside geofence: (-262.2, 91.8) is 0.2 m outside the corrid) | gone | separation 22 vs _4 @738 s (19.96); separation 14 vs 21 @944 s (19.97); separation 14 vs _2 @1042 s (19.63); separation 14 vs _2 @1096 s (19.69) ... | battery, connectivity, ended, hops, landed, separation |
| b008_s8 | yes | FAIL | separation 17 vs _6 @777 s (19.94) | gone | - | battery, ended, landed |
| b008_s9 | yes | FAIL | separation 17 vs _6 @779 s (19.82) | gone | - | battery, ended, landed |
| b009_s10 | yes | FAIL | separation 14 vs 21 @822 s (19.62) | gone | separation _1 vs 16 @1323 s (5.49) | battery, ended, landed, separation |
| b009_s11 | yes | FAIL | separation 18 vs _6 @762 s (19.61) | gone | separation 12 vs _7 @1262 s (5.5) | battery, ended, landed, separation |
| b009_s12 | yes | FAIL | separation 15 vs _5 @1429 s (20.0) | gone | separation 14 vs 21 @936 s (19.99); separation 14 vs 21 @941 s (19.95); separation _3 vs _5 @1526 s (19.92); separation 15 vs _2 @1549 s (19.99) ... | battery, connectivity, coverage, ended, hops, landed, pads, separation, speed_cmd |
| b009_s2 | yes | FAIL | separation _3 vs _8 @1326 s (20.0) | gone | separation _8 vs _9 @1530 s (5.4); geofence 14 @1616 s (outside geofence: (-221.4, -250.2) is 0.2 m outside the corr); separation _1 vs _2 @1733 s (12.0); separation _1 vs 22 @1748 s (19.83) ... | battery, connectivity, coverage, ended, geofence, landed, pads, separation |
| b009_s4 | yes | FAIL | separation 14 vs 19 @880 s (19.86) | gone | separation 14 vs 22 @1000 s (19.9); separation 17 vs 23 @1002 s (19.94); separation 14 vs 22 @1053 s (19.67); separation 16 vs _2 @1053 s (19.88) ... | battery, connectivity, coverage, ended, hops, landed, separation |
| b009_s5 | yes | FAIL | separation 15 vs _5 @1468 s (19.99) | gone | separation 18 vs 23 @778 s (19.72); separation _8 vs _9 @1472 s (5.36) | battery, connectivity, coverage, ended, hops, landed, pads, separation |
| b009_s6 | yes | FAIL | separation _3 vs _7 @1190 s (19.89) | gone | separation 17 vs 18 @804 s (19.75); separation 19 vs _4 @1075 s (19.98); separation 10 vs 19 @1145 s (19.95); separation _1 vs 22 @1145 s (19.33) ... | battery, connectivity, coverage, ended, hops, landed, pads, separation |
| b009_s7 | yes | FAIL | geofence 18 @772 s (outside geofence: (-282.5, 77.7) is 0.0 m outside the corrid) | gone | separation 12 vs 14 @970 s (19.97); separation 17 vs 23 @988 s (19.97); separation 14 vs 21 @1040 s (19.87); separation 12 vs 21 @1092 s (19.82) ... | battery, connectivity, coverage, ended, hops, landed, separation |
| b009_s8 | yes | FAIL | separation 22 vs _7 @1122 s (19.86) | gone | separation _8 vs _9 @1490 s (5.45); separation _0 vs 22 @1622 s (5.47) | battery, coverage, ended, landed, separation |
| b009_s9 | yes | FAIL | separation 17 vs 18 @762 s (19.99) | gone | separation 12 vs _7 @1262 s (5.45) | battery, ended, landed, separation |
| sim_shakedown1_0655 | yes | FAIL | separation 10 vs 12 @923 s (19.88) | gone | geofence _0 @830 s (outside geofence: (-221.4, 250.2) is 0.2 m outside the corri); geofence 18 @834 s (outside geofence: (-262.2, 91.7) is 0.0 m outside the corrid); separation 12 vs 21 @992 s (19.93); separation 12 vs 21 @1044 s (19.93) ... | battery, connectivity, coverage, ended, geofence, hops, landed, pads, separation |
| sim_shakedown4_1132 | yes | FAIL | separation 22 vs _4 @682 s (19.99) | gone | separation 17 vs 18 @800 s (19.92); separation 17 vs 18 @808 s (19.87) | battery, connectivity, ended, hops, landed, separation |
