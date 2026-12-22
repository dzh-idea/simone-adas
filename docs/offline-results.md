# Offline measurements

All 41 offline scenario groups passed. Each block contains the CTest output for synthetic observations and a kinematic vehicle model.

Distances are metres and times are seconds. Speed fields ending in kmh are in km/h. The other speed fields are m/s. The road tests report peak and RMS displacement from the navigation reference, including intended lane changes. Use only lane-keeping segments for PID acceptance. A negative min_lead means overlapping station intervals. The independent oriented-box clearance checks actual contact. Infinity means that no relevant event or object was measured.

For road tests, edge is the minimum signed distance to the permitted corridor edge. ax is the maximum absolute longitudinal acceleration in m/s². shift_s and centered_s are timestamps for the first lane change. brake_s and aeb_s distinguish first pedal demand from emergency takeover. aeb_ttc_s is the longitudinal TTC at takeover. Crossing hazards may lack a finite TTC. steer_rate and peak_jerk are maxima in rad/s and m/s³. mode_changes counts controller state changes. gap_rmse and speed_rmse use the last four seconds of the 32 s following trials. The gap reference is queueGap + headway times lead speed. A parking sample distinguishes bay centre and heading errors from exit position and heading.

## scenario_01

```text
case=1 variant=0 final_gap=0.804039 dwell=15.25 dt=0.0500 time=25.0000 s=53.3460 d=0.0004 peak=0.0030 rmse=0.0011 edge=0.8949 clearance=0.8036 min_lead=0.7935 vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=16.9500 steer_rate=0.0337 mode_changes=0 brake_s=4.7000 aeb_s=inf aeb_ttc_s=inf peak_jerk=35.4100 contacts=0 edge_exits=0 state=obstacle
case=1 variant=1 final_gap=0.8022 dwell=14.8800 dt=0.0800 time=25.0400 s=61.3478 d=-0.0012 peak=0.0063 rmse=0.0026 edge=0.8892 clearance=0.8012 min_lead=0.7917 vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=15.1200 steer_rate=0.0421 mode_changes=0 brake_s=5.6800 aeb_s=inf aeb_ttc_s=inf peak_jerk=25.5083 contacts=0 edge_exits=0 state=obstacle
```

## scenario_02

```text
case=2 variant=0 final_gap=0.804448 dwell=11.8 dt=0.0500 time=25.0000 s=85.7067 d=0.0005 peak=0.0031 rmse=0.0014 edge=0.8947 clearance=0.8040 min_lead=0.7939 vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=12.6000 steer_rate=0.0337 mode_changes=1 brake_s=6.9000 aeb_s=inf aeb_ttc_s=inf peak_jerk=32.0203 contacts=0 edge_exits=0 state=obstacle
case=2 variant=1 final_gap=0.8030 dwell=11.6800 dt=0.0800 time=25.0400 s=88.7081 d=-0.0007 peak=0.0063 rmse=0.0029 edge=0.8892 clearance=0.8026 min_lead=0.7925 vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=12.0000 steer_rate=0.0421 mode_changes=1 brake_s=8.9600 aeb_s=inf aeb_ttc_s=inf peak_jerk=23.9933 contacts=0 edge_exits=0 state=obstacle
```

## scenario_03

```text
case=3 variant=0 first_brake=0.7 dt=0.0500 time=18.8000 s=125.2710 d=0.0001 peak=0.0031 rmse=0.0018 edge=0.8948 clearance=1.1040 min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=1.1000 steer_rate=0.0337 mode_changes=1 brake_s=0.7000 aeb_s=inf aeb_ttc_s=inf peak_jerk=58.6578 contacts=0 edge_exits=0 state=cruise
case=3 variant=1 first_brake=0.7200 dt=0.0800 time=18.8000 s=125.4490 d=-0.0000 peak=0.0064 rmse=0.0038 edge=0.8893 clearance=1.0938 min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=1.2000 steer_rate=0.0421 mode_changes=1 brake_s=0.7200 aeb_s=inf aeb_ttc_s=inf peak_jerk=43.7354 contacts=0 edge_exits=0 state=cruise
```

## scenario_04

```text
case=4 variant=0 camera_samples=553 recovery=1.25 overshoot=0 dt=0.0500 time=27.6500 s=230.4159 d=0.0010 peak=0.0520 rmse=0.0093 edge=0.7626 clearance=inf min_lead=inf vmin_kmh=30.0000 ax=0.0000 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0500 steer_rate=0.7500 mode_changes=0 brake_s=inf aeb_s=inf aeb_ttc_s=inf peak_jerk=0.0000 contacts=0 edge_exits=0 state=cruise
case=4 variant=1 camera_samples=303 recovery=2.1600 overshoot=0.0000 dt=0.0800 time=24.2400 s=230.2779 d=0.0079 peak=0.1667 rmse=0.0326 edge=0.6376 clearance=inf min_lead=inf vmin_kmh=34.2000 ax=0.0000 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0000 steer_rate=0.7500 mode_changes=0 brake_s=inf aeb_s=inf aeb_ttc_s=inf peak_jerk=0.0000 contacts=0 edge_exits=0 state=cruise
```

## scenario_05

```text
case=5 variant=0 camera_samples=552 recovery=1.25 overshoot=0 dt=0.0500 time=27.6000 s=230.0052 d=0.0004 peak=0.0520 rmse=0.0124 edge=0.7626 clearance=inf min_lead=inf vmin_kmh=30.0000 ax=0.0000 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0500 steer_rate=0.7500 mode_changes=0 brake_s=inf aeb_s=inf aeb_ttc_s=inf peak_jerk=0.0000 contacts=0 edge_exits=0 state=cruise
case=5 variant=1 camera_samples=303 recovery=2.1600 overshoot=0.0000 dt=0.0800 time=24.2400 s=230.3088 d=0.0077 peak=0.1667 rmse=0.0342 edge=0.6376 clearance=inf min_lead=inf vmin_kmh=34.2000 ax=0.0000 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0000 steer_rate=0.7500 mode_changes=0 brake_s=inf aeb_s=inf aeb_ttc_s=inf peak_jerk=0.0000 contacts=0 edge_exits=0 state=cruise
```

## scenario_06

```text
case=6 variant=0 camera_samples=553 recovery=1.2 overshoot=0.000750298 dt=0.0500 time=27.6500 s=230.4139 d=-0.0009 peak=0.0544 rmse=0.0098 edge=0.7626 clearance=inf min_lead=inf vmin_kmh=30.0000 ax=0.0000 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0500 steer_rate=0.7500 mode_changes=0 brake_s=inf aeb_s=inf aeb_ttc_s=inf peak_jerk=0.0000 contacts=0 edge_exits=0 state=cruise
case=6 variant=1 camera_samples=303 recovery=0.6400 overshoot=0.0889 dt=0.0800 time=24.2400 s=230.2866 d=0.0052 peak=0.1150 rmse=0.0151 edge=0.7812 clearance=inf min_lead=inf vmin_kmh=34.2000 ax=0.0000 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0000 steer_rate=0.3102 mode_changes=0 brake_s=inf aeb_s=inf aeb_ttc_s=inf peak_jerk=0.0000 contacts=0 edge_exits=0 state=cruise
```

## scenario_07

```text
dt_s=0.0500 duration_s=61.2000 stopped_s=10.2500 reverse_m=9.8348 shifts=2 min_gap_m=0.5327 min_edge_m=0.5577 bay_yaw_error_rad=0.0002 final_error_m=0.0061 bay_center_error_m=0.0079 exit_yaw_rad=0.0000 bay_long_m=0.0079 bay_lat_m=0.0005 ax=3.7743 peak_jerk=75.4862 contact=0 line_gap_m=0.3061 sensors=1 obstacle_hold=0 predicted=0 dropout=0 gps_loss=0 phase=6
dt_s=0.0200 duration_s=67.8400 stopped_s=10.2200 reverse_m=9.8356 shifts=2 min_gap_m=0.5313 min_edge_m=0.5563 bay_yaw_error_rad=0.0002 final_error_m=0.0083 bay_center_error_m=0.0066 exit_yaw_rad=0.0000 bay_long_m=0.0065 bay_lat_m=-0.0006 ax=8.0000 peak_jerk=460.0000 contact=0 line_gap_m=0.3083 sensors=0 obstacle_hold=1 predicted=1 dropout=1 gps_loss=1 phase=6
dt_s=0.0800 duration_s=61.7600 stopped_s=10.2400 reverse_m=9.8469 shifts=2 min_gap_m=0.5272 min_edge_m=0.5522 bay_yaw_error_rad=0.0000 final_error_m=0.0005 bay_center_error_m=0.0022 exit_yaw_rad=0.0000 bay_long_m=0.0022 bay_lat_m=-0.0001 ax=1.9232 peak_jerk=24.0406 contact=0 line_gap_m=0.3005 sensors=1 obstacle_hold=0 predicted=0 dropout=0 gps_loss=0 phase=6
dt_s=0.0500 duration_s=59.6000 stopped_s=10.2500 reverse_m=8.9565 shifts=2 min_gap_m=0.2102 min_edge_m=0.5562 bay_yaw_error_rad=0.0011 final_error_m=0.0006 bay_center_error_m=0.0078 exit_yaw_rad=0.0000 bay_long_m=0.0072 bay_lat_m=0.0030 ax=3.5117 peak_jerk=70.2335 contact=0 line_gap_m=0.3006 sensors=1 obstacle_hold=0 predicted=0 dropout=0 gps_loss=0 phase=6
```

## scenario_08

```text
dt_s=0.0500 duration_s=59.1500 stopped_s=10.2500 reverse_m=8.0074 shifts=2 min_gap_m=0.1656 min_edge_m=0.2732 bay_yaw_error_rad=0.0018 final_error_m=0.0013 bay_center_error_m=0.0023 exit_yaw_rad=0.0000 bay_long_m=0.0018 bay_lat_m=0.0015 ax=3.5509 peak_jerk=71.0172 contact=0 line_gap_m=0.3013 sensors=1 obstacle_hold=0 predicted=0 dropout=0 gps_loss=0 phase=6
dt_s=0.0200 duration_s=65.4600 stopped_s=10.2200 reverse_m=7.8723 shifts=2 min_gap_m=0.2092 min_edge_m=0.3725 bay_yaw_error_rad=0.0038 final_error_m=0.0066 bay_center_error_m=0.2189 exit_yaw_rad=0.0000 bay_long_m=-0.1929 bay_lat_m=-0.1035 ax=8.0000 peak_jerk=460.0000 contact=0 line_gap_m=0.3066 sensors=0 obstacle_hold=1 predicted=1 dropout=1 gps_loss=1 phase=6
dt_s=0.0800 duration_s=59.6800 stopped_s=10.2400 reverse_m=8.1348 shifts=2 min_gap_m=0.2514 min_edge_m=0.2764 bay_yaw_error_rad=0.0012 final_error_m=0.0034 bay_center_error_m=0.0052 exit_yaw_rad=0.0000 bay_long_m=0.0049 bay_lat_m=0.0017 ax=2.0931 peak_jerk=26.1634 contact=0 line_gap_m=0.3034 sensors=1 obstacle_hold=0 predicted=0 dropout=0 gps_loss=0 phase=6
dt_s=0.0500 duration_s=57.1500 stopped_s=10.2500 reverse_m=7.0105 shifts=2 min_gap_m=0.1751 min_edge_m=0.5239 bay_yaw_error_rad=0.0020 final_error_m=0.0010 bay_center_error_m=0.6033 exit_yaw_rad=0.0000 bay_long_m=-0.5480 bay_lat_m=0.2524 ax=3.5704 peak_jerk=71.4078 contact=0 line_gap_m=0.3010 sensors=1 obstacle_hold=0 predicted=0 dropout=0 gps_loss=0 phase=6
```

## scenario_09

```text
case=9 variant=0 sign_kmh=29.568 dt=0.0500 time=12.9000 s=135.1546 d=0.0000 peak=0.0049 rmse=0.0024 edge=0.8941 clearance=inf min_lead=inf vmin_kmh=29.5680 ax=2.5000 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0500 steer_rate=0.0173 mode_changes=0 brake_s=1.7000 aeb_s=inf aeb_ttc_s=inf peak_jerk=48.3339 contacts=0 edge_exits=0 state=cruise
case=9 variant=1 sign_kmh=39.5680 dt=0.0800 time=11.8400 s=157.7624 d=-0.0009 peak=0.0105 rmse=0.0061 edge=0.8874 clearance=inf min_lead=inf vmin_kmh=39.5680 ax=2.5000 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0000 steer_rate=0.0216 mode_changes=0 brake_s=3.6000 aeb_s=inf aeb_ttc_s=inf peak_jerk=27.1903 contacts=0 edge_exits=0 state=cruise
```

## scenario_10

```text
case=10 variant=0 line_error=0.253383 red_hold=3.25 restart=0.15 dt=0.0500 time=17.2000 s=92.3241 d=-0.0035 peak=0.0037 rmse=0.0017 edge=0.8946 clearance=inf min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=5.0000 steer_rate=0.0316 mode_changes=2 brake_s=2.1500 aeb_s=inf aeb_ttc_s=inf peak_jerk=50.0000 contacts=0 edge_exits=0 state=cruise
case=10 variant=1 line_error=0.2530 red_hold=1.8400 restart=0.2000 dt=0.0800 time=17.2800 s=110.7669 d=-0.0077 peak=0.0078 rmse=0.0038 edge=0.8888 clearance=inf min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=3.5200 steer_rate=0.0303 mode_changes=2 brake_s=0.0000 aeb_s=inf aeb_ttc_s=inf peak_jerk=40.6250 contacts=0 edge_exits=0 state=cruise
```

## scenario_11

```text
case=11 variant=0 final_gap=0.804248 dwell=4.8 dt=0.0500 time=25.0000 s=145.3458 d=0.0001 peak=0.0031 rmse=0.0017 edge=0.8947 clearance=0.8040 min_lead=0.7937 vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=6.0500 steer_rate=0.0337 mode_changes=0 brake_s=15.7500 aeb_s=inf aeb_ttc_s=inf peak_jerk=25.3998 contacts=0 edge_exits=0 state=obstacle
case=11 variant=1 final_gap=0.8043 dwell=5.0400 dt=0.0800 time=25.0400 s=145.3457 d=0.0003 peak=0.0063 rmse=0.0036 edge=0.8892 clearance=0.8037 min_lead=0.7938 vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=5.2800 steer_rate=0.0421 mode_changes=0 brake_s=15.7600 aeb_s=inf aeb_ttc_s=inf peak_jerk=24.8417 contacts=0 edge_exits=0 state=obstacle
```

## scenario_12

```text
case=12 variant=0 first_brake=1.8 dt=0.0500 time=16.6500 s=125.3793 d=0.0016 peak=0.0035 rmse=0.0020 edge=0.8946 clearance=1.1703 min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=1.0000 steer_rate=0.0288 mode_changes=2 brake_s=1.8000 aeb_s=inf aeb_ttc_s=inf peak_jerk=61.5471 contacts=0 edge_exits=0 state=cruise
case=12 variant=1 first_brake=1.7600 dt=0.0800 time=16.6400 s=125.1122 d=0.0034 peak=0.0072 rmse=0.0042 edge=0.8890 clearance=1.1549 min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=0.9600 steer_rate=0.0360 mode_changes=2 brake_s=1.7600 aeb_s=inf aeb_ttc_s=inf peak_jerk=37.3284 contacts=0 edge_exits=0 state=cruise
```

## scenario_13

```text
case=13 variant=0 stable=0 signal=0 return_signal=6.25 dt=0.0500 time=28.4000 s=200.3154 d=0.0017 peak=3.6094 rmse=1.4165 edge=0.1753 clearance=2.3327 min_lead=6.5000 vmin_kmh=0.0000 ax=2.5000 aeb_samples=0 stops=1 shift_s=1.0000 centered_s=5.8000 stall=1.9000 steer_rate=0.7500 mode_changes=5 brake_s=0.0000 aeb_s=inf aeb_ttc_s=inf peak_jerk=50.0000 contacts=0 edge_exits=0 state=cruise
case=13 variant=1 stable=0.0000 signal=0.0000 return_signal=5.6800 dt=0.0800 time=28.6400 s=200.1833 d=-0.0008 peak=3.6171 rmse=1.3697 edge=0.1606 clearance=0.2075 min_lead=2.9000 vmin_kmh=0.0000 ax=2.5000 aeb_samples=0 stops=1 shift_s=1.0400 centered_s=5.6000 stall=1.6000 steer_rate=0.7500 mode_changes=4 brake_s=0.0000 aeb_s=inf aeb_ttc_s=inf peak_jerk=31.2500 contacts=0 edge_exits=0 state=cruise
```

## scenario_14

```text
case=14 variant=0 gap_rmse=0.00799644 gap_peak=0.0118454 speed_rmse=0.00265236 follow_error=0.00395446 hold=0 max_lead=24.1508 dt=0.0500 time=32.0000 s=180.0705 d=0.0016 peak=0.0023 rmse=0.0014 edge=0.8951 clearance=4.8486 min_lead=21.8437 vmin_kmh=19.9858 ax=1.5249 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0500 steer_rate=0.0376 mode_changes=0 brake_s=1.3000 aeb_s=inf aeb_ttc_s=inf peak_jerk=4.0000 contacts=0 edge_exits=0 state=follow
case=14 variant=1 gap_rmse=0.0080 gap_peak=0.0119 speed_rmse=0.0027 follow_error=0.0040 hold=0.0000 max_lead=24.1510 dt=0.0800 time=32.0000 s=180.0704 d=0.0035 peak=0.0048 rmse=0.0030 edge=0.8898 clearance=4.8468 min_lead=21.8437 vmin_kmh=19.9855 ax=1.4800 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0800 steer_rate=0.0469 mode_changes=0 brake_s=1.2800 aeb_s=inf aeb_ttc_s=inf peak_jerk=4.0000 contacts=0 edge_exits=0 state=follow
```

## scenario_15

```text
case=15 variant=0 gap_rmse=0.00797526 gap_peak=0.0118633 speed_rmse=0.00265289 follow_error=0.0039638 hold=0 max_lead=24.1502 dt=0.0500 time=32.0000 s=180.0705 d=0.0010 peak=0.0605 rmse=0.0145 edge=0.7190 clearance=7.4789 min_lead=21.8415 vmin_kmh=19.9818 ax=1.5209 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0500 steer_rate=0.1557 mode_changes=0 brake_s=1.3000 aeb_s=inf aeb_ttc_s=inf peak_jerk=4.0000 contacts=0 edge_exits=0 state=follow
case=15 variant=1 gap_rmse=0.0080 gap_peak=0.0119 speed_rmse=0.0027 follow_error=0.0040 hold=0.0000 max_lead=24.1469 dt=0.0800 time=32.0000 s=180.0704 d=0.0029 peak=0.0758 rmse=0.0197 edge=0.6736 clearance=4.6188 min_lead=21.8373 vmin_kmh=19.9768 ax=1.4800 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0800 steer_rate=0.3289 mode_changes=0 brake_s=1.2800 aeb_s=inf aeb_ttc_s=inf peak_jerk=4.0000 contacts=0 edge_exits=0 state=follow
```

## scenario_16

```text
case=16 variant=0 stable=0 signal=0 return_signal=5.15 dt=0.0500 time=22.4000 s=200.2141 d=0.0027 peak=3.6008 rmse=1.5924 edge=0.7881 clearance=1.4442 min_lead=32.4099 vmin_kmh=25.2000 ax=2.5000 aeb_samples=0 stops=0 shift_s=1.0000 centered_s=4.8000 stall=0.0500 steer_rate=0.1434 mode_changes=6 brake_s=inf aeb_s=inf aeb_ttc_s=inf peak_jerk=50.0000 contacts=0 edge_exits=0 state=cruise
case=16 variant=1 stable=0.0000 signal=0.4000 return_signal=6.0000 dt=0.0800 time=22.3200 s=200.0911 d=0.0060 peak=3.6074 rmse=1.6756 edge=0.7859 clearance=1.4450 min_lead=36.0154 vmin_kmh=28.8000 ax=2.5000 aeb_samples=0 stops=0 shift_s=1.4400 centered_s=5.2800 stall=0.0000 steer_rate=0.1578 mode_changes=7 brake_s=inf aeb_s=inf aeb_ttc_s=inf peak_jerk=31.2500 contacts=0 edge_exits=0 state=cruise
```

## scenario_17

```text
case=17 variant=0 stable=0 signal=0 return_signal=9.4 dt=0.0500 time=26.9000 s=200.4058 d=-0.0023 peak=3.6065 rmse=1.8831 edge=0.4595 clearance=1.7977 min_lead=19.1500 vmin_kmh=0.0000 ax=2.5000 aeb_samples=0 stops=1 shift_s=1.0000 centered_s=6.0500 stall=1.9000 steer_rate=0.5844 mode_changes=5 brake_s=0.0000 aeb_s=inf aeb_ttc_s=inf peak_jerk=50.0000 contacts=0 edge_exits=0 state=cruise
case=17 variant=1 stable=0.0000 signal=0.0000 return_signal=9.2800 dt=0.0800 time=26.8000 s=200.5379 d=-0.0033 peak=3.6106 rmse=1.9107 edge=0.4509 clearance=1.7947 min_lead=19.1500 vmin_kmh=0.0000 ax=2.5000 aeb_samples=0 stops=1 shift_s=1.0400 centered_s=5.7600 stall=1.6000 steer_rate=0.4773 mode_changes=6 brake_s=0.0000 aeb_s=inf aeb_ttc_s=inf peak_jerk=31.2500 contacts=0 edge_exits=0 state=cruise
```

## scenario_18

```text
case=18 variant=0 wait_gap=0.254382 release_after=1 dt=0.0500 time=13.3500 s=83.3181 d=-0.0038 peak=0.0038 rmse=0.0018 edge=0.8945 clearance=5.2847 min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=2.0000 steer_rate=0.0348 mode_changes=1 brake_s=1.1500 aeb_s=inf aeb_ttc_s=inf peak_jerk=67.7290 contacts=0 edge_exits=0 state=cruise
case=18 variant=1 wait_gap=0.2558 release_after=1.0400 dt=0.0800 time=13.3600 s=89.3750 d=-0.0078 peak=0.0079 rmse=0.0039 edge=0.8887 clearance=5.3075 min_lead=inf vmin_kmh=0.1386 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=1.1200 steer_rate=0.0395 mode_changes=1 brake_s=1.4400 aeb_s=inf aeb_ttc_s=inf peak_jerk=32.5458 contacts=0 edge_exits=0 state=cruise
```

## scenario_19

```text
case=19 variant=0 camera_samples=552 recovery=1.25 overshoot=0 dt=0.0500 time=27.6000 s=230.0025 d=0.0008 peak=0.0520 rmse=0.0138 edge=0.7313 clearance=1.7101 min_lead=inf vmin_kmh=30.0000 ax=0.0000 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0500 steer_rate=0.7500 mode_changes=0 brake_s=inf aeb_s=inf aeb_ttc_s=inf peak_jerk=0.0000 contacts=0 edge_exits=0 state=cruise
case=19 variant=1 camera_samples=307 recovery=2.1600 overshoot=0.0000 dt=0.0800 time=24.5600 s=230.1899 d=0.0037 peak=0.1667 rmse=0.0377 edge=0.6376 clearance=1.6680 min_lead=inf vmin_kmh=32.8367 ax=3.6250 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0000 steer_rate=0.7500 mode_changes=0 brake_s=3.2000 aeb_s=inf aeb_ttc_s=inf peak_jerk=45.3084 contacts=0 edge_exits=0 state=cruise
```

## scenario_20

```text
case=20 variant=0 line_error=0.253383 red_hold=9.25 restart=0.15 dt=0.0500 time=23.2000 s=92.3241 d=-0.0037 peak=0.0037 rmse=0.0015 edge=0.8946 clearance=inf min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=11.0000 steer_rate=0.0316 mode_changes=2 brake_s=2.1500 aeb_s=inf aeb_ttc_s=inf peak_jerk=50.0000 contacts=0 edge_exits=0 state=cruise
case=20 variant=1 line_error=0.2530 red_hold=7.8400 restart=0.2000 dt=0.0800 time=23.2800 s=110.7669 d=-0.0073 peak=0.0078 rmse=0.0033 edge=0.8888 clearance=inf min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=9.5200 steer_rate=0.0303 mode_changes=2 brake_s=0.0000 aeb_s=inf aeb_ttc_s=inf peak_jerk=40.6250 contacts=0 edge_exits=0 state=cruise
```

## scenario_21

```text
case=21 variant=0 stable=22.4 signal=0 return_signal=inf dt=0.0500 time=30.5500 s=200.0514 d=3.6003 peak=3.6066 rmse=3.1911 edge=0.4595 clearance=1.8000 min_lead=5.6336 vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=2 shift_s=2.6500 centered_s=8.1500 stall=3.9000 steer_rate=0.5554 mode_changes=2 brake_s=0.0000 aeb_s=inf aeb_ttc_s=inf peak_jerk=122.5000 contacts=0 edge_exits=0 state=follow
case=21 variant=1 stable=22.4000 signal=0.0000 return_signal=inf dt=0.0800 time=30.5600 s=200.1314 d=3.6004 peak=3.6106 rmse=3.1899 edge=0.4490 clearance=1.8000 min_lead=5.6983 vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=2 shift_s=2.6400 centered_s=8.1600 stall=3.9200 steer_rate=0.4796 mode_changes=2 brake_s=0.0000 aeb_s=inf aeb_ttc_s=inf peak_jerk=76.5625 contacts=0 edge_exits=0 state=follow
```

## scenario_22

```text
case=22 variant=0 gap_rmse=0.00799644 gap_peak=0.0118454 speed_rmse=0.00265236 follow_error=0.00395446 hold=0 max_lead=24.1508 dt=0.0500 time=32.0000 s=180.0705 d=0.0016 peak=0.0023 rmse=0.0014 edge=0.8951 clearance=21.8526 min_lead=21.8437 vmin_kmh=19.9858 ax=1.5249 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0500 steer_rate=0.0376 mode_changes=0 brake_s=8.0000 aeb_s=inf aeb_ttc_s=inf peak_jerk=4.0000 contacts=0 edge_exits=0 state=follow
case=22 variant=1 gap_rmse=0.0080 gap_peak=0.0119 speed_rmse=0.0027 follow_error=0.0040 hold=0.0000 max_lead=24.1510 dt=0.0800 time=32.0000 s=180.0704 d=0.0035 peak=0.0048 rmse=0.0030 edge=0.8898 clearance=4.8468 min_lead=21.8437 vmin_kmh=19.9855 ax=1.4800 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0800 steer_rate=0.0469 mode_changes=0 brake_s=8.0000 aeb_s=inf aeb_ttc_s=inf peak_jerk=4.0000 contacts=0 edge_exits=0 state=follow
```

## scenario_23

```text
case=23 variant=0 gap_rmse=0.0080114 gap_peak=0.0119082 speed_rmse=0.00265256 follow_error=0.00398774 hold=0 max_lead=35.6303 dt=0.0500 time=32.0000 s=210.1466 d=0.0016 peak=0.0035 rmse=0.0017 edge=0.8946 clearance=21.8530 min_lead=21.8437 vmin_kmh=19.9858 ax=2.5000 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0500 steer_rate=0.0376 mode_changes=0 brake_s=9.0500 aeb_s=inf aeb_ttc_s=inf peak_jerk=4.0000 contacts=0 edge_exits=0 state=follow
case=23 variant=1 gap_rmse=0.0080 gap_peak=0.0119 speed_rmse=0.0027 follow_error=0.0041 hold=0.0000 max_lead=35.4980 dt=0.0800 time=32.0000 s=210.1465 d=0.0035 peak=0.0074 rmse=0.0035 edge=0.8889 clearance=4.8399 min_lead=21.8437 vmin_kmh=19.9856 ax=2.5000 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0800 steer_rate=0.0469 mode_changes=0 brake_s=9.0400 aeb_s=inf aeb_ttc_s=inf peak_jerk=4.0000 contacts=0 edge_exits=0 state=follow
```

## scenario_24

```text
case=24 variant=0 cut_gap=12.6845 pre_m=123.348 post_m=189.75 dt=0.0500 time=35.0000 s=334.8481 d=-0.0033 peak=0.0037 rmse=0.0023 edge=0.8946 clearance=11.2142 min_lead=11.2023 vmin_kmh=14.8057 ax=2.5000 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.1000 steer_rate=0.0288 mode_changes=0 brake_s=2.1500 aeb_s=inf aeb_ttc_s=inf peak_jerk=4.0000 contacts=0 edge_exits=0 state=follow
case=24 variant=1 cut_gap=12.4814 pre_m=143.0500 post_m=169.9094 dt=0.0800 time=35.0400 s=335.2480 d=-0.0068 peak=0.0078 rmse=0.0049 edge=0.8888 clearance=1.7922 min_lead=11.2084 vmin_kmh=14.4728 ax=2.5000 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.0800 steer_rate=0.0360 mode_changes=0 brake_s=2.1600 aeb_s=inf aeb_ttc_s=inf peak_jerk=4.0000 contacts=0 edge_exits=0 state=follow
```

## scenario_25

```text
case=25 variant=0 gap_rmse=0.14689 gap_peak=0.351333 speed_rmse=0.10047 follow_error=0.236791 hold=3 max_lead=24.1508 dt=0.0500 time=32.0000 s=129.2343 d=0.0017 peak=0.0023 rmse=0.0012 edge=0.8951 clearance=11.5407 min_lead=11.5303 vmin_kmh=0.0000 ax=1.5249 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=5.0500 steer_rate=0.0376 mode_changes=2 brake_s=1.3000 aeb_s=inf aeb_ttc_s=inf peak_jerk=4.2779 contacts=0 edge_exits=0 state=follow
case=25 variant=1 gap_rmse=0.1526 gap_peak=0.3593 speed_rmse=0.1012 follow_error=0.2353 hold=3.1200 max_lead=24.1510 dt=0.0800 time=32.0000 s=129.2375 d=0.0035 peak=0.0048 rmse=0.0024 edge=0.8898 clearance=4.8438 min_lead=11.5385 vmin_kmh=0.0000 ax=1.4924 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=5.1200 steer_rate=0.0469 mode_changes=2 brake_s=1.2800 aeb_s=inf aeb_ttc_s=inf peak_jerk=4.4999 contacts=0 edge_exits=0 state=follow
```

## scenario_26

```text
case=26 variant=0 stable=0 signal=0 return_signal=5.4 dt=0.0500 time=22.4000 s=200.2138 d=0.0027 peak=3.6033 rmse=2.4511 edge=0.7881 clearance=1.8011 min_lead=32.4099 vmin_kmh=25.2000 ax=2.5000 aeb_samples=0 stops=0 shift_s=1.0000 centered_s=4.8000 stall=0.0500 steer_rate=0.1437 mode_changes=7 brake_s=inf aeb_s=inf aeb_ttc_s=inf peak_jerk=50.0000 contacts=0 edge_exits=0 state=cruise
case=26 variant=1 stable=0.0000 signal=0.4000 return_signal=6.2400 dt=0.0800 time=22.3200 s=200.0915 d=0.0058 peak=3.6074 rmse=2.5080 edge=0.7860 clearance=1.7893 min_lead=36.1143 vmin_kmh=28.8000 ax=2.5000 aeb_samples=0 stops=0 shift_s=1.4400 centered_s=5.2800 stall=0.0000 steer_rate=0.1568 mode_changes=5 brake_s=inf aeb_s=inf aeb_ttc_s=inf peak_jerk=31.2500 contacts=0 edge_exits=0 state=cruise
```

## scenario_27

```text
case=27 variant=0 stable=0 signal=0 return_signal=6.35 dt=0.0500 time=22.4000 s=200.2148 d=0.0024 peak=3.6026 rmse=1.7967 edge=0.7881 clearance=0.5936 min_lead=30.4099 vmin_kmh=25.2000 ax=2.5000 aeb_samples=0 stops=0 shift_s=1.0000 centered_s=4.8000 stall=0.0500 steer_rate=0.1472 mode_changes=5 brake_s=inf aeb_s=inf aeb_ttc_s=inf peak_jerk=50.0000 contacts=0 edge_exits=0 state=cruise
case=27 variant=1 stable=0.0000 signal=0.1600 return_signal=7.2000 dt=0.0800 time=22.3200 s=200.0902 d=0.0063 peak=3.6063 rmse=1.9093 edge=0.7860 clearance=0.6026 min_lead=36.2782 vmin_kmh=28.8000 ax=2.5000 aeb_samples=0 stops=0 shift_s=1.2000 centered_s=5.0400 stall=0.0000 steer_rate=0.1447 mode_changes=5 brake_s=inf aeb_s=inf aeb_ttc_s=inf peak_jerk=31.2500 contacts=0 edge_exits=0 state=cruise
```

## scenario_28

```text
case=28 variant=0 stable=22.05 signal=0 return_signal=inf dt=0.0500 time=30.9500 s=275.3450 d=3.5971 peak=3.6033 rmse=3.1535 edge=0.7882 clearance=1.7951 min_lead=10.6928 vmin_kmh=23.4893 ax=3.6250 aeb_samples=0 stops=0 shift_s=4.8000 centered_s=8.9000 stall=0.0500 steer_rate=0.1441 mode_changes=3 brake_s=5.1000 aeb_s=inf aeb_ttc_s=inf peak_jerk=97.5809 contacts=0 edge_exits=0 state=cruise
case=28 variant=1 stable=21.3600 signal=0.0000 return_signal=inf dt=0.0800 time=30.9600 s=275.3740 d=3.5937 peak=3.6067 rmse=3.1055 edge=0.7860 clearance=1.7897 min_lead=10.8211 vmin_kmh=22.1797 ax=3.6250 aeb_samples=0 stops=0 shift_s=5.4400 centered_s=9.6000 stall=0.0800 steer_rate=0.1478 mode_changes=3 brake_s=5.7600 aeb_s=inf aeb_ttc_s=inf peak_jerk=67.0275 contacts=0 edge_exits=0 state=cruise
```

## scenario_29

```text
case=29 variant=0 stable=17.05 signal=0.45 return_signal=inf dt=0.0500 time=22.3500 s=200.0566 d=3.6029 peak=3.6038 rmse=3.2952 edge=0.7880 clearance=inf min_lead=inf vmin_kmh=25.2000 ax=2.5000 aeb_samples=0 stops=0 shift_s=1.4500 centered_s=5.3000 stall=0.0500 steer_rate=0.1445 mode_changes=3 brake_s=inf aeb_s=inf aeb_ttc_s=inf peak_jerk=50.0000 contacts=0 edge_exits=0 state=cruise
case=29 variant=1 stable=17.0400 signal=0.4000 return_signal=inf dt=0.0800 time=22.3200 s=200.3847 d=3.6062 peak=3.6074 rmse=3.2945 edge=0.7860 clearance=84.1500 min_lead=88.6727 vmin_kmh=28.8000 ax=2.5000 aeb_samples=0 stops=0 shift_s=1.4400 centered_s=5.2800 stall=0.0000 steer_rate=0.1459 mode_changes=4 brake_s=inf aeb_s=inf aeb_ttc_s=inf peak_jerk=31.2500 contacts=0 edge_exits=0 state=cruise
```

## scenario_30

```text
case=30 variant=0 wait_gap=0.256314 release_after=1.25 dt=0.0500 time=13.0500 s=83.4777 d=-0.0022 peak=0.0037 rmse=0.0018 edge=0.8946 clearance=4.7991 min_lead=inf vmin_kmh=0.1314 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=1.7000 steer_rate=0.0348 mode_changes=1 brake_s=1.1500 aeb_s=inf aeb_ttc_s=inf peak_jerk=67.7290 contacts=0 edge_exits=0 state=cruise
case=30 variant=1 wait_gap=0.2558 release_after=1.6000 dt=0.0800 time=13.3600 s=89.3750 d=-0.0078 peak=0.0079 rmse=0.0039 edge=0.8887 clearance=4.9287 min_lead=inf vmin_kmh=0.1386 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=1.1200 steer_rate=0.0395 mode_changes=1 brake_s=1.4400 aeb_s=inf aeb_ttc_s=inf peak_jerk=32.5458 contacts=0 edge_exits=0 state=cruise
```

## scenario_31

```text
case=31 variant=0 wait_gap=0.297779 release_after=1.1 dt=0.0500 time=13.5000 s=83.4070 d=-0.0033 peak=0.0038 rmse=0.0018 edge=0.8945 clearance=5.6543 min_lead=6.0189 vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=2.1500 steer_rate=0.0348 mode_changes=1 brake_s=1.1500 aeb_s=inf aeb_ttc_s=inf peak_jerk=67.7290 contacts=0 edge_exits=0 state=cruise
case=31 variant=1 wait_gap=0.3593 release_after=1.1200 dt=0.0800 time=13.5200 s=89.6189 d=-0.0066 peak=0.0079 rmse=0.0039 edge=0.8887 clearance=5.8293 min_lead=6.2046 vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=1.6800 steer_rate=0.0395 mode_changes=1 brake_s=1.4400 aeb_s=inf aeb_ttc_s=inf peak_jerk=39.1960 contacts=0 edge_exits=0 state=cruise
```

## scenario_32

```text
case=32 variant=0 wait_gap=0.253132 release_after=0.9 dt=0.0500 time=20.1500 s=83.1622 d=0.0018 peak=0.0036 rmse=0.0014 edge=0.8946 clearance=17.0042 min_lead=16.9939 vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=7.0000 steer_rate=0.0348 mode_changes=1 brake_s=1.1500 aeb_s=inf aeb_ttc_s=inf peak_jerk=67.7290 contacts=0 edge_exits=0 state=follow
case=32 variant=1 wait_gap=0.2517 release_after=0.8800 dt=0.0800 time=20.1600 s=89.2319 d=0.0039 peak=0.0079 rmse=0.0031 edge=0.8887 clearance=17.0018 min_lead=16.9922 vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=5.7600 steer_rate=0.0395 mode_changes=1 brake_s=1.4400 aeb_s=inf aeb_ttc_s=inf peak_jerk=16.3221 contacts=0 edge_exits=0 state=follow
```

## scenario_33

```text
case=33 variant=0 wait_gap=0.254382 release_after=1.05 dt=0.0500 time=15.9000 s=83.3181 d=0.0009 peak=0.0038 rmse=0.0016 edge=0.8946 clearance=3.5594 min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=4.5500 steer_rate=0.0348 mode_changes=1 brake_s=1.1500 aeb_s=inf aeb_ttc_s=inf peak_jerk=67.7290 contacts=0 edge_exits=0 state=cruise
case=33 variant=1 wait_gap=0.2527 release_after=1.1200 dt=0.0800 time=15.9200 s=89.2072 d=0.0026 peak=0.0079 rmse=0.0036 edge=0.8887 clearance=3.5918 min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=3.3600 steer_rate=0.0395 mode_changes=1 brake_s=1.4400 aeb_s=inf aeb_ttc_s=inf peak_jerk=31.2500 contacts=0 edge_exits=0 state=cruise
```

## scenario_34

```text
case=34 variant=0 wait_gap=0.254382 release_after=0.8 dt=0.0500 time=15.2000 s=83.3181 d=-0.0034 peak=0.0037 rmse=0.0017 edge=0.8945 clearance=4.9303 min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=3.8500 steer_rate=0.0348 mode_changes=1 brake_s=1.1500 aeb_s=inf aeb_ttc_s=inf peak_jerk=67.7290 contacts=0 edge_exits=0 state=cruise
case=34 variant=1 wait_gap=0.2527 release_after=0.8000 dt=0.0800 time=15.2000 s=89.2072 d=-0.0073 peak=0.0079 rmse=0.0037 edge=0.8886 clearance=4.9292 min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=2.6400 steer_rate=0.0395 mode_changes=1 brake_s=1.4400 aeb_s=inf aeb_ttc_s=inf peak_jerk=31.2500 contacts=0 edge_exits=0 state=cruise
```

## scenario_35

```text
case=35 variant=0 wait_gap=0.254382 release_after=0.8 dt=0.0500 time=15.2000 s=83.3181 d=-0.0034 peak=0.0037 rmse=0.0017 edge=0.8945 clearance=4.8605 min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=3.8500 steer_rate=0.0348 mode_changes=1 brake_s=1.1500 aeb_s=inf aeb_ttc_s=inf peak_jerk=67.7290 contacts=0 edge_exits=0 state=cruise
case=35 variant=1 wait_gap=0.2527 release_after=0.8000 dt=0.0800 time=15.2000 s=89.2072 d=-0.0073 peak=0.0079 rmse=0.0037 edge=0.8886 clearance=4.8673 min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=2.6400 steer_rate=0.0395 mode_changes=1 brake_s=1.4400 aeb_s=inf aeb_ttc_s=inf peak_jerk=31.2500 contacts=0 edge_exits=0 state=cruise
```

## scenario_36

```text
case=36 variant=0 wait_gap=0.254382 release_after=0.95 dt=0.0500 time=15.4500 s=83.3181 d=-0.0035 peak=0.0038 rmse=0.0017 edge=0.8945 clearance=3.2255 min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=4.1000 steer_rate=0.0348 mode_changes=1 brake_s=1.1500 aeb_s=inf aeb_ttc_s=inf peak_jerk=67.7290 contacts=0 edge_exits=0 state=cruise
case=36 variant=1 wait_gap=0.2527 release_after=0.9600 dt=0.0800 time=15.4400 s=89.2072 d=-0.0073 peak=0.0079 rmse=0.0037 edge=0.8886 clearance=3.2144 min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=2.8800 steer_rate=0.0395 mode_changes=1 brake_s=1.4400 aeb_s=inf aeb_ttc_s=inf peak_jerk=31.2500 contacts=0 edge_exits=0 state=cruise
```

## scenario_37

```text
case=37 variant=0 wait_gap=0.254382 release_after=1 dt=0.0500 time=13.2000 s=83.3181 d=-0.0034 peak=0.0037 rmse=0.0018 edge=0.8946 clearance=3.2597 min_lead=inf vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=1.8500 steer_rate=0.0348 mode_changes=1 brake_s=1.1500 aeb_s=inf aeb_ttc_s=inf peak_jerk=67.7290 contacts=0 edge_exits=0 state=cruise
case=37 variant=1 wait_gap=0.2558 release_after=1.2000 dt=0.0800 time=13.3600 s=89.3750 d=-0.0078 peak=0.0079 rmse=0.0039 edge=0.8887 clearance=3.4007 min_lead=inf vmin_kmh=0.1386 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=1.1200 steer_rate=0.0395 mode_changes=1 brake_s=1.4400 aeb_s=inf aeb_ttc_s=inf peak_jerk=32.5458 contacts=0 edge_exits=0 state=cruise
```

## scenario_38

```text
case=38 variant=0 wait_gap=0.256314 release_after=1.5 dt=0.0500 time=13.0500 s=83.4777 d=-0.0022 peak=0.0037 rmse=0.0018 edge=0.8946 clearance=4.9559 min_lead=inf vmin_kmh=0.1314 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=1.7000 steer_rate=0.0348 mode_changes=1 brake_s=1.1500 aeb_s=inf aeb_ttc_s=inf peak_jerk=67.7290 contacts=0 edge_exits=0 state=cruise
case=38 variant=1 wait_gap=0.2558 release_after=1.8400 dt=0.0800 time=13.3600 s=89.3750 d=-0.0078 peak=0.0079 rmse=0.0039 edge=0.8887 clearance=5.0057 min_lead=inf vmin_kmh=0.1386 ax=3.6250 aeb_samples=0 stops=1 shift_s=inf centered_s=inf stall=1.1200 steer_rate=0.0395 mode_changes=1 brake_s=1.4400 aeb_s=inf aeb_ttc_s=inf peak_jerk=32.5458 contacts=0 edge_exits=0 state=cruise
```

## scenario_39

```text
case=39 variant=0 first_brake=0 dt=0.0500 time=19.5500 s=125.0470 d=0.0188 peak=0.2032 rmse=0.1133 edge=0.5848 clearance=1.9467 min_lead=8.8066 vmin_kmh=0.0000 ax=8.0000 aeb_samples=87 stops=1 shift_s=inf centered_s=inf stall=5.0000 steer_rate=0.7500 mode_changes=2 brake_s=0.0000 aeb_s=1.2000 aeb_ttc_s=3.2209 peak_jerk=64.0000 contacts=0 edge_exits=0 state=cruise
case=39 variant=1 first_brake=0.0000 dt=0.0800 time=19.5200 s=125.2524 d=0.0163 peak=0.2044 rmse=0.1131 edge=0.8535 clearance=1.9446 min_lead=9.4090 vmin_kmh=0.0000 ax=8.0000 aeb_samples=54 stops=1 shift_s=inf centered_s=inf stall=4.9600 steer_rate=0.7500 mode_changes=2 brake_s=0.0000 aeb_s=1.2000 aeb_ttc_s=3.2163 peak_jerk=64.0000 contacts=0 edge_exits=0 state=cruise
```

## scenario_40

```text
case=40 variant=0 first_brake=0 dt=0.0500 time=15.3500 s=125.1584 d=-0.0034 peak=0.0035 rmse=0.0021 edge=0.8947 clearance=3.1726 min_lead=18.0183 vmin_kmh=7.9946 ax=3.6250 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.2000 steer_rate=0.0288 mode_changes=0 brake_s=0.0000 aeb_s=inf aeb_ttc_s=inf peak_jerk=122.5000 contacts=0 edge_exits=0 state=follow
case=40 variant=1 first_brake=0.0000 dt=0.0800 time=15.2800 s=125.4693 d=-0.0070 peak=0.0074 rmse=0.0043 edge=0.8889 clearance=3.2002 min_lead=18.0193 vmin_kmh=8.7134 ax=3.6250 aeb_samples=0 stops=0 shift_s=inf centered_s=inf stall=0.1600 steer_rate=0.0360 mode_changes=0 brake_s=0.0000 aeb_s=inf aeb_ttc_s=inf peak_jerk=76.5625 contacts=0 edge_exits=0 state=follow
```

## scenario_41

```text
case=41 variant=0 completion=0.999991 signs=5 lights=3 dt=0.0500 time=335.4500 s=3679.9676 d=-0.0007 peak=3.6004 rmse=0.4295 edge=0.7938 clearance=2.4476 min_lead=60.1357 vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=3 shift_s=114.2500 centered_s=118.0500 stall=8.9000 steer_rate=0.2845 mode_changes=13 brake_s=9.0500 aeb_s=inf aeb_ttc_s=inf peak_jerk=93.3186 contacts=0 edge_exits=0 state=finish
case=41 variant=1 completion=1.0000 signs=5 lights=3 dt=0.0800 time=339.2800 s=3679.9701 d=-0.0018 peak=3.6105 rmse=0.4271 edge=0.7811 clearance=2.4448 min_lead=59.8657 vmin_kmh=0.0000 ax=3.6250 aeb_samples=0 stops=3 shift_s=113.6000 centered_s=117.5200 stall=7.8400 steer_rate=0.3001 mode_changes=13 brake_s=8.9600 aeb_s=inf aeb_ttc_s=inf peak_jerk=60.6671 contacts=0 edge_exits=0 state=finish
```
