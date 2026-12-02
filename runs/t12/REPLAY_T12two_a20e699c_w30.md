# Replay of the two-sortie library on `T12two_a20e699c_w30`

## The batch (sweep time first)

| seed | sweep s per sortie | pass | failures now |
|---|---|---|---|
| 1 | - | fail | pair start s1 191 (_1-12 19.99 m); stall ? s0 0 (did not end); sweep s2 1800 (None); battery  0 (0 over, longest 0 s) |
| 2 | - | fail | stall ? s0 0 (did not end); sweep s2 1800 (None); battery  0 (0 over, longest 0 s) |
| 3 | - | fail | pair start s1 191 (_1-12 19.77 m); stall ? s0 0 (did not end); sweep s2 1800 (None); battery  0 (0 over, longest 0 s) |
| 4 | - | fail | pair start s1 190 (_1-12 19.92 m); stall ? s0 0 (did not end); sweep s2 1800 (None); battery  0 (0 over, longest 0 s) |
| 5 | - | fail | pair start s1 190 (_1-12 19.78 m); stall ? s0 0 (did not end); sweep s2 1800 (None); battery  0 (0 over, longest 0 s) |
| 6 | 152 | fail | stall land s1 515 (did not end); sweep s2 1800 (None); battery  0 (16 over, longest 4079.7 s) |
| 7 | - | fail | stall form s1 222 (did not end); sweep s2 1800 (None); battery  0 (0 over, longest 0 s) |
| 8 | - | fail | stall ? s0 0 (did not end); sweep s2 1800 (None); battery  0 (0 over, longest 0 s) |

## Library cases: 110 gone, 201 remain; 1 new

| case | old failure | now |
|---|---|---|
| T12two_0664fe23_14_s1 | stall land s1 505 (did not end) | GONE (seed fails otherwise) |
| T12two_0664fe23_14_s1 | sweep s2 1800 (None) | REMAINS |
| T12two_0664fe23_14_s1 | battery  0 (14 over, longest 4073.9 s) | REMAINS |
| T12two_0664fe23_14_s2 | stall land s1 501 (did not end) | GONE (seed fails otherwise) |
| T12two_0664fe23_14_s2 | sweep s2 1800 (None) | REMAINS |
| T12two_0664fe23_14_s2 | battery  0 (14 over, longest 4073.7 s) | REMAINS |
| T12two_0664fe23_14_s3 | stall land s1 502 (did not end) | GONE (seed fails otherwise) |
| T12two_0664fe23_14_s3 | sweep s2 1800 (None) | REMAINS |
| T12two_0664fe23_14_s3 | battery  0 (14 over, longest 4073.1 s) | REMAINS |
| T12two_0664fe23_14_s4 | stall land s1 504 (did not end) | GONE (seed fails otherwise) |
| T12two_0664fe23_14_s4 | sweep s2 1800 (None) | REMAINS |
| T12two_0664fe23_14_s4 | battery  0 (14 over, longest 4074.7 s) | REMAINS |
| T12two_0664fe23_14_s5 | stall land s1 503 (did not end) | GONE (seed fails otherwise) |
| T12two_0664fe23_14_s5 | sweep s2 1800 (None) | REMAINS |
| T12two_0664fe23_14_s5 | battery  0 (14 over, longest 4075.9 s) | REMAINS |
| T12two_0664fe23_14_s6 | stall land s1 506 (did not end) | REMAINS |
| T12two_0664fe23_14_s6 | sweep s2 1800 (None) | REMAINS |
| T12two_0664fe23_14_s6 | battery  0 (14 over, longest 4075.5 s) | REMAINS |
| T12two_0664fe23_14_s7 | stall land s1 504 (did not end) | GONE (seed fails otherwise) |
| T12two_0664fe23_14_s7 | sweep s2 1800 (None) | REMAINS |
| T12two_0664fe23_14_s7 | battery  0 (14 over, longest 4076.0 s) | REMAINS |
| T12two_0664fe23_14_s8 | stall land s1 501 (did not end) | GONE (seed fails otherwise) |
| T12two_0664fe23_14_s8 | sweep s2 1800 (None) | REMAINS |
| T12two_0664fe23_14_s8 | battery  0 (14 over, longest 4075.9 s) | REMAINS |
| T12two_2038b709_a1_s1 (pre re-fit) | pair start s1 161 (_6-_0 19.62 m) | REMAINS |
| T12two_2038b709_a1_s1 (pre re-fit) | stall ? s0 0 (did not end) | REMAINS |
| T12two_2038b709_a1_s1 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_2038b709_a1_s1 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_2038b709_a1_s2 (pre re-fit) | pair start s1 162 (_6-_0 19.88 m) | GONE (seed fails otherwise) |
| T12two_2038b709_a1_s2 (pre re-fit) | stall ? s0 0 (did not end) | REMAINS |
| T12two_2038b709_a1_s2 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_2038b709_a1_s2 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_2038b709_a1_s3 (pre re-fit) | pair start s1 161 (_6-_0 19.73 m) | REMAINS |
| T12two_2038b709_a1_s3 (pre re-fit) | stall ? s0 0 (did not end) | REMAINS |
| T12two_2038b709_a1_s3 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_2038b709_a1_s3 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_2038b709_a1_s4 (pre re-fit) | pair start s1 164 (10-_4 19.66 m) | REMAINS |
| T12two_2038b709_a1_s4 (pre re-fit) | stall ? s0 0 (did not end) | REMAINS |
| T12two_2038b709_a1_s4 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_2038b709_a1_s4 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_2038b709_a1_s5 (pre re-fit) | pair start s1 163 (10-_4 19.83 m) | REMAINS |
| T12two_2038b709_a1_s5 (pre re-fit) | stall ? s0 0 (did not end) | REMAINS |
| T12two_2038b709_a1_s5 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_2038b709_a1_s5 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_2038b709_a1_s6 (pre re-fit) | pair start s1 165 (10-_4 19.91 m) | GONE (seed fails otherwise) |
| T12two_2038b709_a1_s6 (pre re-fit) | stall ? s0 0 (did not end) | GONE (seed fails otherwise) |
| T12two_2038b709_a1_s6 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_2038b709_a1_s6 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_2038b709_a1_s7 (pre re-fit) | pair start s1 164 (_6-_0 19.74 m) | GONE (seed fails otherwise) |
| T12two_2038b709_a1_s7 (pre re-fit) | stall ? s0 0 (did not end) | GONE (seed fails otherwise) |
| T12two_2038b709_a1_s7 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_2038b709_a1_s7 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_2038b709_a1_s8 (pre re-fit) | pair start s1 161 (_6-_0 19.88 m) | GONE (seed fails otherwise) |
| T12two_2038b709_a1_s8 (pre re-fit) | stall ? s0 0 (did not end) | REMAINS |
| T12two_2038b709_a1_s8 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_2038b709_a1_s8 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_25adf3c2_50m_s2 (pre re-fit) | pair land s2 2307 (_4-13 19.97 m) | GONE (seed fails otherwise) |
| T12two_25adf3c2_50m_s2 (pre re-fit) | stall land s2 1942 (did not end) | GONE (seed fails otherwise) |
| T12two_25adf3c2_50m_s2 (pre re-fit) | sweep s2 1800 ([90.8, 443.4]) | REMAINS |
| T12two_25adf3c2_50m_s2 (pre re-fit) | battery  0 (2 over, longest 1108.4 s) | REMAINS |
| T12two_25adf3c2_50m_s3 (pre re-fit) | pair land s1 857 (10-_0 19.99 m) | GONE (seed fails otherwise) |
| T12two_25adf3c2_50m_s3 (pre re-fit) | stall land s1 613 (did not end) | GONE (seed fails otherwise) |
| T12two_25adf3c2_50m_s3 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_25adf3c2_50m_s3 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_25adf3c2_50m_s6 (pre re-fit) | pair land s1 796 (_9-_3 20.0 m) | GONE (seed fails otherwise) |
| T12two_25adf3c2_50m_s6 (pre re-fit) | stall land s1 614 (did not end) | REMAINS |
| T12two_25adf3c2_50m_s6 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_25adf3c2_50m_s6 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_25adf3c2_50m_s7 (pre re-fit) | pair land s2 2400 (12-16 19.95 m) | GONE (seed fails otherwise) |
| T12two_25adf3c2_50m_s7 (pre re-fit) | stall land s2 1941 (did not end) | GONE (seed fails otherwise) |
| T12two_25adf3c2_50m_s7 (pre re-fit) | sweep s2 1800 ([104.1, 443.4]) | REMAINS |
| T12two_25adf3c2_50m_s7 (pre re-fit) | battery  0 (2 over, longest 1108.7 s) | REMAINS |
| T12two_25adf3c2_50m_s8 (pre re-fit) | pair land s1 937 (17-_7 19.73 m) | GONE (seed fails otherwise) |
| T12two_25adf3c2_50m_s8 (pre re-fit) | stall land s1 611 (did not end) | GONE (seed fails otherwise) |
| T12two_25adf3c2_50m_s8 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_25adf3c2_50m_s8 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_46b9f5eb_14_s6 | pair land s1 1019 (16-10 5.49 m) | GONE (seed fails otherwise) |
| T12two_46b9f5eb_14_s6 | stall land s1 503 (did not end) | REMAINS |
| T12two_46b9f5eb_14_s6 | sweep s2 1800 (None) | REMAINS |
| T12two_46b9f5eb_14_s6 | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_52333ae3_14_s1 | pair land s3 3740 (16-10 5.4 m) | GONE (seed fails otherwise) |
| T12two_52333ae3_14_s1 | stall land s3 3094 (did not end) | GONE (seed fails otherwise) |
| T12two_52333ae3_14_s1 | sweep s2 1800 ([-0.2, 0.3]) | REMAINS |
| T12two_52333ae3_14_s1 | battery  0 (2 over, longest 1094.1 s) | REMAINS |
| T12two_52333ae3_14_s2 | stall launch s3 2684 (did not end) | GONE (seed fails otherwise) |
| T12two_52333ae3_14_s2 | sweep s2 1800 (None) | REMAINS |
| T12two_52333ae3_14_s2 | battery  0 (2 over, longest 1091.4 s) | REMAINS |
| T12two_52333ae3_14_s3 | stall launch s4 3902 (did not end) | GONE (seed fails otherwise) |
| T12two_52333ae3_14_s3 | sweep s2 1800 ([-0.2, 0.4]) | REMAINS |
| T12two_52333ae3_14_s3 | battery  0 (3 over, longest 1100.3 s) | REMAINS |
| T12two_52333ae3_14_s4 | stall launch s4 3907 (did not end) | GONE (seed fails otherwise) |
| T12two_52333ae3_14_s4 | sweep s2 1800 ([-0.2, 0.2]) | REMAINS |
| T12two_52333ae3_14_s4 | battery  0 (3 over, longest 1093.8 s) | REMAINS |
| T12two_52333ae3_14_s5 | stall launch s2 1472 (did not end) | GONE (seed fails otherwise) |
| T12two_52333ae3_14_s5 | sweep s2 1800 (None) | REMAINS |
| T12two_52333ae3_14_s5 | battery  0 (1 over, longest 1090.7 s) | REMAINS |
| T12two_52333ae3_14_s6 | stall launch s2 1472 (did not end) | GONE (seed fails otherwise) |
| T12two_52333ae3_14_s6 | sweep s2 1800 (None) | REMAINS |
| T12two_52333ae3_14_s6 | battery  0 (1 over, longest 1096.7 s) | REMAINS |
| T12two_52333ae3_14_s7 | stall form s4 4075 (did not end) | GONE (seed fails otherwise) |
| T12two_52333ae3_14_s7 | sweep s2 1800 ([-0.1, 0.4]) | REMAINS |
| T12two_52333ae3_14_s7 | battery  0 (3 over, longest 1098.1 s) | REMAINS |
| T12two_52333ae3_14_s8 | stall launch s2 1472 (did not end) | GONE (seed fails otherwise) |
| T12two_52333ae3_14_s8 | sweep s2 1800 (None) | REMAINS |
| T12two_52333ae3_14_s8 | battery  0 (1 over, longest 1088.5 s) | REMAINS |
| T12two_5f5dff24_50m_s1 (pre re-fit) | pair land s1 839 (_8-15 19.99 m) | GONE (seed fails otherwise) |
| T12two_5f5dff24_50m_s1 (pre re-fit) | stall land s1 613 (did not end) | GONE (seed fails otherwise) |
| T12two_5f5dff24_50m_s1 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_5f5dff24_50m_s1 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_5f5dff24_50m_s2 (pre re-fit) | pair land s1 1004 (_4-13 19.95 m) | GONE (seed fails otherwise) |
| T12two_5f5dff24_50m_s2 (pre re-fit) | stall land s1 611 (did not end) | GONE (seed fails otherwise) |
| T12two_5f5dff24_50m_s2 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_5f5dff24_50m_s2 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_5f5dff24_50m_s3 (pre re-fit) | pair land s2 2331 (_4-13 20.0 m) | GONE (seed fails otherwise) |
| T12two_5f5dff24_50m_s3 (pre re-fit) | stall land s2 1945 (did not end) | GONE (seed fails otherwise) |
| T12two_5f5dff24_50m_s3 (pre re-fit) | sweep s2 1800 ([63.8, 443.4]) | REMAINS |
| T12two_5f5dff24_50m_s3 (pre re-fit) | battery  0 (1 over, longest 1096.4 s) | REMAINS |
| T12two_5f5dff24_50m_s4 (pre re-fit) | pair land s1 836 (_8-15 19.93 m) | GONE (seed fails otherwise) |
| T12two_5f5dff24_50m_s4 (pre re-fit) | stall land s1 611 (did not end) | GONE (seed fails otherwise) |
| T12two_5f5dff24_50m_s4 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_5f5dff24_50m_s4 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_5f5dff24_50m_s5 (pre re-fit) | pair land s2 2336 (_4-13 19.97 m) | GONE (seed fails otherwise) |
| T12two_5f5dff24_50m_s5 (pre re-fit) | stall land s2 1947 (did not end) | GONE (seed fails otherwise) |
| T12two_5f5dff24_50m_s5 (pre re-fit) | sweep s2 1800 ([48.4, 443.4]) | REMAINS |
| T12two_5f5dff24_50m_s5 (pre re-fit) | battery  0 (1 over, longest 1083.6 s) | REMAINS |
| T12two_5f5dff24_50m_s6 (pre re-fit) | stall land s1 612 (did not end) | REMAINS |
| T12two_5f5dff24_50m_s6 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_5f5dff24_50m_s6 (pre re-fit) | battery  0 (5 over, longest 4106.7 s) | REMAINS |
| T12two_5f5dff24_50m_s7 (pre re-fit) | pair land s1 909 (_6-10 19.99 m) | GONE (seed fails otherwise) |
| T12two_5f5dff24_50m_s7 (pre re-fit) | stall land s1 612 (did not end) | GONE (seed fails otherwise) |
| T12two_5f5dff24_50m_s7 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_5f5dff24_50m_s7 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_5f5dff24_50m_s8 (pre re-fit) | stall land s1 611 (did not end) | GONE (seed fails otherwise) |
| T12two_5f5dff24_50m_s8 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_5f5dff24_50m_s8 (pre re-fit) | battery  0 (9 over, longest 4106.1 s) | REMAINS |
| T12two_76cbbe0e_50m_s1 (pre re-fit) | pair land s1 775 (15-_9 19.98 m) | GONE (seed fails otherwise) |
| T12two_76cbbe0e_50m_s1 (pre re-fit) | stall land s1 553 (did not end) | GONE (seed fails otherwise) |
| T12two_76cbbe0e_50m_s1 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_76cbbe0e_50m_s1 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_7b0762d5_14_s1 | stall launch s2 1472 (did not end) | GONE (seed fails otherwise) |
| T12two_7b0762d5_14_s1 | sweep s2 1800 (None) | REMAINS |
| T12two_7b0762d5_14_s1 | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_7b0762d5_14_s1 | radio launch s2 1629 (17) | GONE (seed fails otherwise) |
| T12two_7b0762d5_14_s1 | lost land s1 902 (_7 landing) | GONE (seed fails otherwise) |
| T12two_7b0762d5_14_s3 | stall land s1 550 (did not end) | GONE (seed fails otherwise) |
| T12two_7b0762d5_14_s3 | sweep s2 1800 (None) | REMAINS |
| T12two_7b0762d5_14_s3 | battery  0 (2 over, longest 4037.2 s) | REMAINS |
| T12two_7b0762d5_14_s5 | stall launch s2 1472 (did not end) | GONE (seed fails otherwise) |
| T12two_7b0762d5_14_s5 | sweep s2 1800 (None) | REMAINS |
| T12two_7b0762d5_14_s5 | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_7b0762d5_14_s5 | radio launch s2 1628 (17) | GONE (seed fails otherwise) |
| T12two_7b0762d5_14_s5 | lost launch s2 1638 (17 outbound) | GONE (seed fails otherwise) |
| T12two_7b0762d5_14_s6 | stall land s1 550 (did not end) | REMAINS |
| T12two_7b0762d5_14_s6 | sweep s2 1800 (None) | REMAINS |
| T12two_7b0762d5_14_s6 | battery  0 (2 over, longest 4107.9 s) | REMAINS |
| T12two_7b0762d5_14_s7 | stall launch s2 1472 (did not end) | GONE (seed fails otherwise) |
| T12two_7b0762d5_14_s7 | sweep s2 1800 (None) | REMAINS |
| T12two_7b0762d5_14_s7 | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_7b0762d5_14_s7 | radio launch s2 1629 (17) | GONE (seed fails otherwise) |
| T12two_7b0762d5_14_s7 | lost launch s2 1640 (17 outbound) | GONE (seed fails otherwise) |
| T12two_7b0762d5_14_s8 | stall launch s2 1472 (did not end) | GONE (seed fails otherwise) |
| T12two_7b0762d5_14_s8 | sweep s2 1800 (None) | REMAINS |
| T12two_7b0762d5_14_s8 | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_7bb9fa0a_14_s1 (pre re-fit) | stall ? s0 0 (did not end) | REMAINS |
| T12two_7bb9fa0a_14_s1 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_7bb9fa0a_14_s1 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_7bb9fa0a_14_s2 (pre re-fit) | sweep s2 1800 ([-0.0, 0.2]) | REMAINS |
| T12two_7bb9fa0a_14_s2 (pre re-fit) | battery  0 (6 over, longest 1269.0 s) | REMAINS |
| T12two_7bb9fa0a_14_s2 (pre re-fit) | radio start s1 222 (17) | GONE (seed fails otherwise) |
| T12two_7bb9fa0a_14_s3 (pre re-fit) | stall land s2 1941 (did not end) | GONE (seed fails otherwise) |
| T12two_7bb9fa0a_14_s3 (pre re-fit) | sweep s2 1800 ([-0.0, 0.3]) | REMAINS |
| T12two_7bb9fa0a_14_s3 (pre re-fit) | battery  0 (10 over, longest 2661.7 s) | REMAINS |
| T12two_7bb9fa0a_14_s3 (pre re-fit) | radio launch s2 1705 (_7) | GONE (seed fails otherwise) |
| T12two_7bb9fa0a_14_s4 (pre re-fit) | sweep s2 1800 ([-0.1, 0.5]) | REMAINS |
| T12two_7bb9fa0a_14_s4 (pre re-fit) | battery  0 (7 over, longest 1283.9 s) | REMAINS |
| T12two_7bb9fa0a_14_s4 (pre re-fit) | radio launch s2 1703 (_7) | GONE (seed fails otherwise) |
| T12two_7bb9fa0a_14_s5 (pre re-fit) | stall ? s0 0 (did not end) | REMAINS |
| T12two_7bb9fa0a_14_s5 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_7bb9fa0a_14_s5 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_7bb9fa0a_14_s6 (pre re-fit) | sweep s2 1800 ([-0.1, 0.2]) | REMAINS |
| T12two_7bb9fa0a_14_s6 (pre re-fit) | battery  0 (7 over, longest 1290.8 s) | REMAINS |
| T12two_7bb9fa0a_14_s6 (pre re-fit) | radio form s2 1784 (14) | GONE (seed fails otherwise) |
| T12two_7bb9fa0a_14_s7 (pre re-fit) | stall ? s0 0 (did not end) | GONE (seed fails otherwise) |
| T12two_7bb9fa0a_14_s7 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_7bb9fa0a_14_s7 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_7bb9fa0a_14_s8 (pre re-fit) | pair land s2 2577 (12-16 19.83 m) | GONE (seed fails otherwise) |
| T12two_7bb9fa0a_14_s8 (pre re-fit) | stall land s2 1942 (did not end) | GONE (seed fails otherwise) |
| T12two_7bb9fa0a_14_s8 (pre re-fit) | sweep s2 1800 ([-0.0, 0.1]) | REMAINS |
| T12two_7bb9fa0a_14_s8 (pre re-fit) | battery  0 (5 over, longest 1282.8 s) | REMAINS |
| T12two_7bb9fa0a_14_s8 (pre re-fit) | radio form s2 1850 (_3) | GONE (seed fails otherwise) |
| T12two_809e8e56_50m_s1 (pre re-fit) | stall land s1 611 (did not end) | GONE (seed fails otherwise) |
| T12two_809e8e56_50m_s1 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_809e8e56_50m_s1 (pre re-fit) | battery  0 (8 over, longest 4088.5 s) | REMAINS |
| T12two_809e8e56_50m_s2 (pre re-fit) | stall land s1 613 (did not end) | GONE (seed fails otherwise) |
| T12two_809e8e56_50m_s2 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_809e8e56_50m_s2 (pre re-fit) | battery  0 (5 over, longest 4086.5 s) | REMAINS |
| T12two_809e8e56_50m_s4 (pre re-fit) | stall land s1 612 (did not end) | GONE (seed fails otherwise) |
| T12two_809e8e56_50m_s4 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_809e8e56_50m_s4 (pre re-fit) | battery  0 (5 over, longest 4079.0 s) | REMAINS |
| T12two_809e8e56_50m_s5 (pre re-fit) | stall form s1 296 (did not end) | GONE (seed fails otherwise) |
| T12two_809e8e56_50m_s5 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_809e8e56_50m_s5 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_809e8e56_50m_s6 (pre re-fit) | stall land s1 611 (did not end) | REMAINS |
| T12two_809e8e56_50m_s6 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_809e8e56_50m_s6 (pre re-fit) | battery  0 (5 over, longest 4080.3 s) | REMAINS |
| T12two_809e8e56_50m_s7 (pre re-fit) | pair land s2 2602 (12-16 20.0 m) | GONE (seed fails otherwise) |
| T12two_809e8e56_50m_s7 (pre re-fit) | stall land s2 1965 (did not end) | GONE (seed fails otherwise) |
| T12two_809e8e56_50m_s7 (pre re-fit) | sweep s2 1800 ([-0.0, 0.2]) | REMAINS |
| T12two_809e8e56_50m_s7 (pre re-fit) | battery  0 (5 over, longest 1320.3 s) | REMAINS |
| T12two_809e8e56_50m_s8 (pre re-fit) | stall land s1 612 (did not end) | GONE (seed fails otherwise) |
| T12two_809e8e56_50m_s8 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_809e8e56_50m_s8 (pre re-fit) | battery  0 (8 over, longest 4086.6 s) | REMAINS |
| T12two_97fe1087_14_s1 | stall launch s4 3978 (did not end) | GONE (seed fails otherwise) |
| T12two_97fe1087_14_s1 | sweep s2 1800 ([-0.3, 0.6]) | REMAINS |
| T12two_97fe1087_14_s1 | battery  0 (3 over, longest 1128.6 s) | REMAINS |
| T12two_97fe1087_14_s2 | stall land s3 3165 (did not end) | GONE (seed fails otherwise) |
| T12two_97fe1087_14_s2 | sweep s2 1800 ([-0.4, 0.4]) | REMAINS |
| T12two_97fe1087_14_s2 | battery  0 (4 over, longest 1412.4 s) | REMAINS |
| T12two_97fe1087_14_s3 | stall launch s4 3970 (did not end) | GONE (seed fails otherwise) |
| T12two_97fe1087_14_s3 | sweep s2 1800 ([-0.2, 0.5]) | REMAINS |
| T12two_97fe1087_14_s3 | battery  0 (3 over, longest 1121.6 s) | REMAINS |
| T12two_97fe1087_14_s4 | stall launch s4 3996 (did not end) | GONE (seed fails otherwise) |
| T12two_97fe1087_14_s4 | sweep s2 1800 ([-0.0, 0.5]) | REMAINS |
| T12two_97fe1087_14_s4 | battery  0 (4 over, longest 1136.1 s) | REMAINS |
| T12two_97fe1087_14_s5 | stall launch s4 3979 (did not end) | GONE (seed fails otherwise) |
| T12two_97fe1087_14_s5 | sweep s2 1800 ([-0.1, 0.4]) | REMAINS |
| T12two_97fe1087_14_s5 | battery  0 (4 over, longest 1126.6 s) | REMAINS |
| T12two_97fe1087_14_s6 | stall launch s4 3975 (did not end) | GONE (seed fails otherwise) |
| T12two_97fe1087_14_s6 | sweep s2 1800 ([-0.0, 0.4]) | REMAINS |
| T12two_97fe1087_14_s6 | battery  0 (3 over, longest 1124.5 s) | REMAINS |
| T12two_97fe1087_14_s7 | stall launch s4 3993 (did not end) | GONE (seed fails otherwise) |
| T12two_97fe1087_14_s7 | sweep s2 1800 ([-0.0, 0.9]) | REMAINS |
| T12two_97fe1087_14_s7 | battery  0 (4 over, longest 1137.3 s) | REMAINS |
| T12two_97fe1087_14_s8 | stall launch s4 3980 (did not end) | GONE (seed fails otherwise) |
| T12two_97fe1087_14_s8 | sweep s2 1800 ([-0.0, 0.4]) | REMAINS |
| T12two_97fe1087_14_s8 | battery  0 (3 over, longest 1131.2 s) | REMAINS |
| T12two_c2699636_14_s1 (pre re-fit) | pair land s1 741 (_9-_3 19.4 m) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s1 (pre re-fit) | stall land s1 620 (did not end) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s1 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_c2699636_14_s1 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_c2699636_14_s1 (pre re-fit) | radio start s1 257 (11) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s2 (pre re-fit) | pair land s1 746 (_9-_3 19.96 m) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s2 (pre re-fit) | stall land s1 624 (did not end) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s2 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_c2699636_14_s2 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_c2699636_14_s3 (pre re-fit) | pair land s1 752 (_9-_3 19.96 m) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s3 (pre re-fit) | stall land s1 628 (did not end) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s3 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_c2699636_14_s3 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_c2699636_14_s3 (pre re-fit) | radio start s1 259 (11) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s4 (pre re-fit) | pair land s1 752 (15-_9 18.33 m) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s4 (pre re-fit) | stall land s1 626 (did not end) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s4 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_c2699636_14_s4 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_c2699636_14_s5 (pre re-fit) | pair land s1 746 (_9-_3 19.98 m) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s5 (pre re-fit) | stall land s1 623 (did not end) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s5 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_c2699636_14_s5 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_c2699636_14_s7 (pre re-fit) | pair land s1 769 (11-_1 19.99 m) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s7 (pre re-fit) | stall land s1 623 (did not end) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s7 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_c2699636_14_s7 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_c2699636_14_s8 (pre re-fit) | pair land s1 749 (15-_9 19.83 m) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s8 (pre re-fit) | stall land s1 625 (did not end) | GONE (seed fails otherwise) |
| T12two_c2699636_14_s8 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_c2699636_14_s8 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_c2699636_14_s8 (pre re-fit) | radio start s1 294 (_5) | GONE (seed fails otherwise) |
| T12two_d0f09b42_14_s2 | stall launch s2 1472 (did not end) | GONE (seed fails otherwise) |
| T12two_d0f09b42_14_s2 | sweep s2 1800 (None) | REMAINS |
| T12two_d0f09b42_14_s2 | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_d0f09b42_14_s4 | stall land s1 550 (did not end) | GONE (seed fails otherwise) |
| T12two_d0f09b42_14_s4 | sweep s2 1800 (None) | REMAINS |
| T12two_d0f09b42_14_s4 | battery  0 (2 over, longest 4108.1 s) | REMAINS |
| T12two_d0f09b42_14_s6 | stall launch s2 1472 (did not end) | GONE (seed fails otherwise) |
| T12two_d0f09b42_14_s6 | sweep s2 1800 (None) | REMAINS |
| T12two_d0f09b42_14_s6 | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_d0f09b42_14_s8 | pair land s2 2429 (_6-_0 5.44 m) | GONE (seed fails otherwise) |
| T12two_d0f09b42_14_s8 | stall land s2 1933 (did not end) | GONE (seed fails otherwise) |
| T12two_d0f09b42_14_s8 | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_f3f1e8ea_a1_s1 (pre re-fit) | pair start s1 158 (12-_6 19.8 m) | REMAINS |
| T12two_f3f1e8ea_a1_s1 (pre re-fit) | stall ? s0 0 (did not end) | REMAINS |
| T12two_f3f1e8ea_a1_s1 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_f3f1e8ea_a1_s1 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_f3f1e8ea_a1_s2 (pre re-fit) | pair start s1 156 (16-10 19.97 m) | GONE (seed fails otherwise) |
| T12two_f3f1e8ea_a1_s2 (pre re-fit) | stall ? s0 0 (did not end) | REMAINS |
| T12two_f3f1e8ea_a1_s2 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_f3f1e8ea_a1_s2 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_f3f1e8ea_a1_s3 (pre re-fit) | pair start s1 154 (16-10 19.91 m) | REMAINS |
| T12two_f3f1e8ea_a1_s3 (pre re-fit) | stall ? s0 0 (did not end) | REMAINS |
| T12two_f3f1e8ea_a1_s3 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_f3f1e8ea_a1_s3 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_f3f1e8ea_a1_s4 (pre re-fit) | pair start s1 154 (16-10 19.96 m) | REMAINS |
| T12two_f3f1e8ea_a1_s4 (pre re-fit) | stall ? s0 0 (did not end) | REMAINS |
| T12two_f3f1e8ea_a1_s4 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_f3f1e8ea_a1_s4 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_f3f1e8ea_a1_s5 (pre re-fit) | pair start s1 154 (16-10 19.93 m) | REMAINS |
| T12two_f3f1e8ea_a1_s5 (pre re-fit) | stall ? s0 0 (did not end) | REMAINS |
| T12two_f3f1e8ea_a1_s5 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_f3f1e8ea_a1_s5 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_f3f1e8ea_a1_s6 (pre re-fit) | pair start s1 141 (_3-16 19.94 m) | GONE (seed fails otherwise) |
| T12two_f3f1e8ea_a1_s6 (pre re-fit) | stall ? s0 0 (did not end) | GONE (seed fails otherwise) |
| T12two_f3f1e8ea_a1_s6 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_f3f1e8ea_a1_s6 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_f3f1e8ea_a1_s7 (pre re-fit) | pair start s1 140 (_3-16 19.92 m) | GONE (seed fails otherwise) |
| T12two_f3f1e8ea_a1_s7 (pre re-fit) | stall ? s0 0 (did not end) | GONE (seed fails otherwise) |
| T12two_f3f1e8ea_a1_s7 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_f3f1e8ea_a1_s7 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |
| T12two_f3f1e8ea_a1_s8 (pre re-fit) | pair start s1 160 (18-12 19.79 m) | GONE (seed fails otherwise) |
| T12two_f3f1e8ea_a1_s8 (pre re-fit) | stall ? s0 0 (did not end) | REMAINS |
| T12two_f3f1e8ea_a1_s8 (pre re-fit) | sweep s2 1800 (None) | REMAINS |
| T12two_f3f1e8ea_a1_s8 (pre re-fit) | battery  0 (0 over, longest 0 s) | REMAINS |

## NEW failures (no case of the seed failed this way)

| seed | failure |
|---|---|
| s7 | stall form s1 222 (did not end) |
