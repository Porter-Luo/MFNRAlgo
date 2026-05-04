# Eye Scan Tool
This is a script which **using ADB shell on-line setting CDR_DELAY & EQ_OFFSET registers** for eye scaning. Then, it would generate csv files as report.


## Requirement
Requires **Android Debug Bridge (adb)** & **Python3** environment.

## How-to-run
```
python eye_scan_tool.py --sensor_idx 1 --sensor_mode 1 --CDR_DELAY_start 0 --CDR_DELAY_end 31 --EQ_OFFSET_start -20 --EQ_OFFSET_end 20 --delay_time 0.033
```

Every argument has default value so you can just run the script without any argument.

```
python eye_scan_tool.py
```


| arg               | default       | meaning    |
|-------------------|---------------|------------|
| sensor_idx        | 1             | sensor index of **Sentest**, which should be 1, 2, 4, 8, 16 ...... |
| sensor_mode       | 0             | sensor mode, 0:preview, 1:capture, 2:video  ... (pixelrate of each mode would impact scaning result)          |
| CDR_DELAY_start   | 0             | setting scan range of CDR_DELAY           |
| CDR_DELAY_end     | 31            | setting scan range of CDR_DELAY           |
| EQ_OFFSET_start   | -31           | setting scan range of EQ_OFFSET           |
| EQ_OFFSET_end     | 31            | setting scan range of EQ_OFFSET           |
| delay_time        | 0             | time duration (seconds) between **flush IRQ status after new setting** and **check new IRQ status**           |



## Results
You will get two csv file after scaning.

In both files, x-axis --> CDR_DELAY, y-axis --> EQ_OFFSET.

In **result.csv**, for each cell, **O** means IRQ status is correct at such **(CDR_DELAY, EQ_OFFSET)** setting, while **X** means IRQ status is fail.

The origin value read from csi_status register is record in **rg_val.csv**.