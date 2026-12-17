# Smart Home Security & LPG Leak Detection with ESP32 and AWS

An ESP32 sensor node that watches a home for **fire, smoke, LPG leaks, intrusion and tampering**. It streams its readings to AWS and sounds a buzzer when the cloud decides something is wrong.

We built it over five milestones for our **IoT and Cloud Computing** course (EE/CE 423/444). It started as four sensors printing JSON to a serial monitor. By the end it was a closed loop:

```
Sensors → ESP32 → AWS (store, analyse, decide) → ESP32 → Buzzer
```

<p align="center">
  <img src="docs/images/hardware1.jpeg" width="32%">
  <img src="docs/images/hardware2.jpeg" width="32%">
  <img src="docs/images/hardware3.jpeg" width="32%">
</p>

---

## What it does

- Reads six sensors every 5 seconds and converts the readings to real units (°C, %RH, ppm, g, °/s).
- Publishes each reading as JSON to **AWS IoT Core** over MQTT with TLS and X.509 certificates.
- An always-on **EC2** processor checks and labels each reading (`NORMAL` / `INFO` / `WARNING` / `DANGER`), stores it in **RDS (MySQL)** and archives the raw messages in **S3**.
- A **Grafana** dashboard shows everything we collected, about 20,000 labelled readings from 9 test scenarios.
- An **IoT rule** picks out dangerous readings and calls a **Lambda** function. The function sends an alarm back to the ESP32, which sounds the buzzer in a different pattern for each alarm type.

## Architecture

![Pipeline architecture](docs/images/architecture.png)

### The pipeline, step by step

1. **ESP32 node:** reads the sensors, applies calibration and builds a JSON payload of about 500 bytes. It publishes to `esp32/pub`.
2. **AWS IoT Core:** the MQTT broker. The device can only connect under its own client ID, publish to `esp32/pub` and subscribe to `esp32/cmd`, because its policy allows nothing else.
3. **EC2 processor** (Python, systemd service): subscribes to the telemetry, rejects bad readings, classifies them with rule-based thresholds and writes them to RDS. It also uploads gzipped JSONL batches to S3 every 30 minutes and runs a daily CSV export with cron.
4. **Amazon RDS (MySQL):** the `sensor_readings` table holds the full history. It is private and only the EC2 security group can reach it.
5. **Grafana on EC2:** 15 panels built on SQL queries, using a read-only database user.
6. **IoT rule → Lambda:** a SQL filter inside IoT Core forwards only dangerous readings, so normal traffic costs nothing:
   ```sql
   SELECT * FROM 'esp32/pub'
   WHERE warmup = 0 AND (
         flame_intensity_pct >= 30
      OR mq2_smoke_ppm >= 100
      OR mq2_lpg_ppm  >= 50
      OR mq6_lpg_ppm  >= 50
      OR sqrt(power(gyro_x_dps,2)+power(gyro_y_dps,2)+power(gyro_z_dps,2)) >= 60 )
   ```
7. **Lambda** (`iot-alarm-trigger`, Python 3.12): chooses the alarm with priority **FIRE > GAS > TAMPER** and publishes a command to `esp32/cmd`.
8. **ESP32 again:** receives the command and plays the buzzer pattern. The buzzer turns itself off after 15 s, so a lost message cannot leave the alarm on.

| Alarm  | Trigger               | Buzzer        |
|--------|-----------------------|---------------|
| FIRE   | Flame ≥ 30 %          | Fast beeps    |
| GAS    | LPG ≥ 50 ppm or smoke ≥ 100 ppm | Continuous |
| TAMPER | Rotation ≥ 60 °/s     | 1 beep/second |

## AWS services used

| Service | What it does here |
|---------|-------------------|
| **IoT Core** | Secure MQTT broker, device identities and certificates, IoT rule |
| **EC2** | Runs the Python processor and the Grafana server |
| **RDS (MySQL)** | Stores every reading |
| **S3** | Raw archive (`raw/`), daily CSVs (`processed/`) and reports |
| **Lambda** | Event-driven alarm decisions |
| **CloudWatch** | Lambda logs and invocation metrics |
| **IAM** | Least-privilege roles and policies |

Everything runs on the **AWS free tier** in `ap-southeast-2`. The course suggested Kinesis Firehose with Athena, but Firehose is not available on the Free plan. The data was already in RDS, so we connected Grafana directly to it. As a side benefit, the dashboard is live and does not wait for a 60-second buffer.

## Hardware

| Component | Measures | Pin |
|-----------|----------|-----|
| ESP32-WROOM (38-pin) | Microcontroller with Wi-Fi | — |
| DHT22 | Temperature, humidity | GPIO 14 |
| PIR HC-SR501 | Motion | GPIO 33 |
| MQ-2 | Smoke / combustible gas | GPIO 34 (ADC) |
| MQ-6 | LPG | GPIO 32 (ADC) |
| IR flame sensor | Flame | GPIO 39 (ADC) |
| MPU6050 | Accelerometer + gyroscope (tamper) | I²C SDA 25 / SCL 26 |
| Active buzzer | Local alarm | GPIO 27 |

The MQ sensors run on 5 V, so their analog outputs pass through a 10k/22k voltage divider before reaching the ESP32's ADC. They are calibrated in clean air with the `cal` serial command, and the R0 values are saved in flash.

## Tools & tech

- **Firmware:** Arduino IDE / C++. Libraries: `PubSubClient`, `WiFiClientSecure`, `DHT`, `Wire`, `Preferences`
- **Cloud:** AWS IoT Core, EC2 (Amazon Linux), RDS MySQL, S3, Lambda, CloudWatch
- **Processing:** Python 3 (MQTT client, MySQL, boto3), systemd, cron
- **Analytics:** Grafana 11
- **Data format:** JSON over MQTT (TLS 1.2, X.509)

## Results

![Grafana: LPG](docs/images/grafana_lpg.png)
![Grafana: Smoke](docs/images/grafana_smoke.png)

<p align="center">
  <img src="docs/images/grafana_gyro.png" width="49%">
  <img src="docs/images/grafana_alerts.png" width="49%">
</p>

- **~20,100 readings** collected over 8 days, with **99.7 % delivery**.
- Of those, 54 % were labelled NORMAL, 37 % INFO (motion only), 6 % WARNING and 3 % DANGER. Danger is rare and short-lived, which is why the alarm has to be automatic.
- Smoke tests reached about 270 ppm on the MQ-2. Gas tests reached LPG peaks of about 67 ppm. Tamper tests pushed the gyroscope to about 250 °/s.
- A sensing cycle takes 100–185 ms, well inside the 5 s publish interval.
- A Lambda cold start took about 450 ms and warm calls took 26–58 ms. Each call used 86 MB of memory.

**Serverless alarm in action:** the IoT rule, the command arriving on `esp32/cmd`, and the Lambda invocations in CloudWatch:

![IoT rule](docs/images/iot_rule.png)
<p align="center">
  <img src="docs/images/esp32_cmd.png" width="49%">
  <img src="docs/images/cloudwatch.png" width="49%">
</p>

## Repository layout

```
.
├── ESP32_IoT_Node_M4_v1.3/ESP32_IoT_Node_M4/
│   ├── ESP32_IoT_Node_M4.ino   # main firmware
│   ├── config.h                # pins, timing, calibration constants
│   ├── json_buf.h              # allocation-free JSON builder
│   └── secrets.example.h       # template for Wi-Fi + AWS credentials
├── docs/images/                # photos and screenshots
└── IoT_Combined_Report.pdf     # full report (milestones 1–5)
```

## Running the firmware

1. Create an IoT Thing in AWS IoT Core and download its certificate, private key and Amazon Root CA 1.
2. Attach a policy that allows `iot:Connect`, `iot:Publish` on `esp32/pub`, and `iot:Subscribe` and `iot:Receive` on `esp32/cmd`.
3. Copy `secrets.example.h` to `secrets.h` and fill in your Wi-Fi details, IoT endpoint and certificates.
4. Install the libraries listed above, choose the ESP32 Dev Module board and upload the firmware.
5. Open the Serial Monitor at 115200 baud. Let the MQ sensors warm up, then run `cal` in clean air. `rate <ms>` changes the publish interval.
6. Watch `esp32/pub` in the IoT Core MQTT test client.

> `secrets.h` is in `.gitignore`. Never commit real certificates or keys.

## Limitations & future work

- MQ sensors need 24–48 hours of burn-in and drift slowly, so they should be recalibrated weekly.
- A phone flashlight can fool the flame sensor. Combining flame with heat or smoke would reduce false alarms.
- Next steps: SNS or SMS notifications, Firehose and Athena at larger scale, and a proper PCB with an enclosure.

## Team

Mubashir Khan · Yousuf Aijaz · Taqi Shah · Shayan Raza · Asad Siddiqui

The full write-up, with calibration details, test scenarios and every screenshot, is in [IoT_Combined_Report.pdf](IoT_Combined_Report.pdf).
