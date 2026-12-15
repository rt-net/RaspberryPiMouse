# RaspberryPiMouse

[![CI](https://github.com/rt-net/RaspberryPiMouse/actions/workflows/driver-cross-build.yml/badge.svg)](https://github.com/rt-net/RaspberryPiMouse/actions/workflows/driver-cross-build.yml)

This repository has the source code and kernel objects
for the Raspberry Pi Mouse.

## Installation

Run the following scripts.

- setting script ([`./utils/set_configs.bash`](https://github.com/rt-net/RaspberryPiMouse/blob/master/utils/set_configs.bash))
- installation script ([`./utils/build_install.bash`](https://github.com/rt-net/RaspberryPiMouse/blob/master/utils/build_install.bash))

以下のスクリプトを実行します
- setting script（[`./utils/set_configs.bash`](https://github.com/rt-net/RaspberryPiMouse/blob/master/utils/set_configs.bash)）
- installation script（[`./utils/build_install.bash`](https://github.com/rt-net/RaspberryPiMouse/blob/master/utils/build_install.bash)）

### for `Raspberry Pi OS`・`Ubuntu`

OSのインストールやネットワークの設定は[デバイスドライバのインストールのチュートリアル](https://rt-net.github.io/tutorials/raspimouse/driver/install.html)を参照してください。
以下は設定ファイルが`/boot/firmware/config.txt`にある環境向けです。古いOSでパスが異なる場合は、後述の注意事項を確認し、手動で設定してください。

以下のコマンドで本リポジトリをダウンロードし、Raspberry Pi本体の設定を行います。

```bash
sudo apt update
cd ~
git clone https://github.com/rt-net/RaspberryPiMouse.git
cd ~/RaspberryPiMouse/utils
./set_configs.bash
sudo reboot
```

再起動後、以下のコマンドを実行してビルドに必要なファイルをインストールします。

```bash
sudo apt install linux-headers-$(uname -r) build-essential
```

以下のコマンドでビルドを実行します。

```bash
cd ~/RaspberryPiMouse/utils
./build_install.bash
```

スクリプトがエラーなく終了し、`ls /dev/rt*`でデバイスファイルが作成されていることを確認してください。
ブザーはドライバの初期化途中で鳴るため、音だけでは読み込み完了を判断できません。

この手順ではドライバは自動起動に登録されません。Raspberry Piを起動するたびに、以下のコマンドでビルドと読み込みを実行してください。

```bash
~/RaspberryPiMouse/utils/build_install.bash
```

カーネルを更新した場合は、再起動後に実行中のカーネルに対応する`linux-headers-$(uname -r)`をインストールしてから実行してください。

### Manual installation

事前に、上記の手順で本リポジトリを`~/RaspberryPiMouse`にダウンロードしてください。
後述の[ドライバの導入の際の注意](#notes-for-the-installation-ドライバの導入の際の注意)に従ってSPI・I2Cなどを設定し、再起動します。
Raspberry Pi 4で`make`を直接実行する場合は、ビルド前に[`rtmouse.h`](./src/drivers/rtmouse.h)の`#define RASPBERRYPI 2`を`#define RASPBERRYPI 4`に変更してください。`build_install.bash`を使う場合は自動で変更されるため、手動変更は不要です。

```bash
sudo apt update
sudo apt install linux-headers-$(uname -r) build-essential
cd ~/RaspberryPiMouse/src/drivers
make clean
make
sudo insmod rtmouse.ko
sudo chmod 666 /dev/rt*
echo 0 > /dev/rtmotoren0
```

## Notes for the installation (ドライバの導入の際の注意)

特定の機能の有効化や、プログラムのビルドのために設定が必要な項目があります。以下の設定をご確認ください。

※[`./utils/set_configs.bash`](./utils/set_configs.bash)は`/boot/firmware/config.txt`を編集します。設定変更は再起動後に反映されます。
古いRaspberry Pi OSなどで設定ファイルが`/boot/config.txt`にある場合は、このスクリプトではなく、実際の設定ファイルに以下の設定を手動で行ってください。
手動で設定を追記する際は、機種別の条件付きセクションにも注意し、全機種共通の設定は`[all]`セクションに記述してください。

### for SPI and I2C

Raspberry Pi OSでは、SPIとI2Cがデフォルトで無効となっているため、有効化する必要があります。

Enable SPI and I2C functions via `raspi-config` command.

`sudo raspi-config` コマンドで設定します。

* SPI機能を「入」にする。
* I2C機能を「入」にする。

Ubuntuで手動設定する場合も、`/boot/firmware/config.txt`で以下の設定が有効になっていることを確認してください。

```ini
dtparam=spi=on
dtparam=i2c_arm=on
```

`set_configs.bash`は既存の`dtparam=spi=off`・`dtparam=i2c_arm=off`の変更と、`#dtparam=spi=on`・`#dtparam=i2c_arm=on`のコメント解除を行います。該当行自体がない場合は追加しないため、手動で追記してください。

### for Raspberry Pi 4

When running `make` directly on Raspberry Pi 4, change `RASPBERRYPI` from `2` to `4` in [`rtmouse.h`](./src/drivers/rtmouse.h). `build_install.bash` detects Raspberry Pi 4 and makes this change automatically.

Raspberry Pi 4ではCPUのレジスタがそれまでのRaspberry Piとは異なります（[issues#21](https://github.com/rt-net/RaspberryPiMouse/issues/21)）。
[`rtmouse.h`](./src/drivers/rtmouse.h)の初期値は`#define RASPBERRYPI 2`です。値`2`はRaspberry Pi 2・3向けの設定です。`make`自体には機種を自動判定する処理がないため、Raspberry Pi 4で`make`を直接実行する場合は`#define RASPBERRYPI 4`に書き換える必要があります。

※[`./utils/build_install.bash`](./utils/build_install.bash)はRaspberry Pi 4を検出すると、[aptでヘッダーを導入した場合](./utils/build_install_header_from_apt_raspi4.bash)・[ソースから導入した場合](./utils/build_install_header_from_source_raspi4.bash)のどちらも`rtmouse.h`を自動で書き換えます。
ただし、自動変更は`2`から`4`への一方向のみです。変更済みのソースコードをRaspberry Pi 2・3に移して使用する場合は、手動で`2`に戻してください。`set_configs.bash`はこの定義を変更しません。

```c
// define the Raspberry Pi version here
// Raspberry Pi 1 B/A/B+/A+: 1
// Raspberry Pi 2 B        : 2
// Raspberry Pi 3 B/A+/B+  : 2
// Raspberry Pi 4 B        : 4
#define RASPBERRYPI 2
```

### for 32-bit OS

Set 32bit-setting to `/boot/firmware/config.txt`.

32-bit版のOSではビルドするために、`/boot/firmware/config.txt`に以下の1行を追加して再起動する必要があります。

```bash
arm_64bit=0
```

ただし、[Raspberry Pi公式ドキュメント](https://www.raspberrypi.com/documentation/computers/linux_kernel.html#32-bit-architecture)によると、Raspberry Pi 4などのBCM2711搭載機ではカーネル6.18以降の32-bitカーネルはサポートされません。その環境では上記設定で32-bitカーネルに切り替えることはできないため、本READMEのネイティブビルド手順には64-bit版OSを使用してください。

### デバイスツリーオーバーレイについて

kernel `5.16`以降では`/boot/firmware/config.txt`に以下の設定を記述し、dtoverlayを設定する必要があります。※[`./utils/set_configs.bash`](https://github.com/rt-net/RaspberryPiMouse/blob/master/utils/set_configs.bash)を実行すると、設定は[自動で書き換わります]((https://github.com/rt-net/RaspberryPiMouse/blob/master/utils/set_configs.bash#L35-#L49))。

```bash
dtoverlay=anyspi:spi0-0,dev="microchip,mcp3204",speed=1000000
```

### パルスカウンタについて

パルスカウンタは値の読み取りにI2Cを使用しています。仕様上は400kHzまでbaudrateを上げることができます（※1）。
I2Cのbaudrateを上げると通信に失敗する場合がある（[issues#13](https://github.com/rt-net/RaspberryPiMouse/issues/13)）ので、基本的にはI2Cのbaudrateはデフォルト値（※2）から変更して62.5kHzに固定してください。

According to
[issues#13](https://github.com/rt-net/RaspberryPiMouse/issues/13),
it may be necessary to set the I2C baudrate lower than the default value.
Add a following new line in `/boot/firmware/config.txt` to change the i2c_baudrate to 62.5 kHz.

`/boot/firmware/config.txt`に以下の1行を追加することでI2Cのbaudrateを62.5kHzに固定することができます。

```bash
dtparam=i2c_baudrate=62500
```

※1　Raspberry Pi 4 Model B（Ubuntu Server `18.04` / `20.04` / `22.04` / `24.04`）を搭載して400kHzで通信できることを確認しています。
※2　現在設定されているI2Cのbaudrateは以下のコマンドを実行することで確認できます。
```
printf "%d\n" 0x$(xxd -ps /sys/class/i2c-adapter/i2c-1/of_node/clock-frequency)
```

## Device files

For example code of device files, please refer to [SampleProgram](./SampleProgram/README.md).

デバイスファイルの使用例は[サンプルプログラム](./SampleProgram/README.md)を参考にしてください。

### Light sensor x4 (Input)

Read `/dev/rtlightsensor0` to get proximity (0:far ~ 4095:close) of objects detected by light sensors.

`/dev/rtlightsensor0`を読み取り、光センサで検出された物体の近接度 (0:遠い ~ 4095:近い)を取得します。

```sh
# cat /dev/rtlightsensor0
# Return value: [front right] [right] [left] [front left]
cat /dev/rtlightsensor0
 # 9 2 13 3
```

### Switch x3 (Input)

Read `/dev/rtswitch0` ~ `/dev/rtswitch2` to get the switches on/off state.

`/dev/rtswitch0` ~ `/dev/rtswitch2` を読み取りスイッチのON/OFF状態を取得します。

```sh
# cat /dev/rtswitch[0,1]
# Return value: 1(Open), 0(Pressed)
cat /dev/rtswitch0
```

### Buzzer (Output)

Write 0 ~ 20000 to `/dev/rtbuzzer0` to beep the buzzer.

`/dev/rtbuzzer0` に0 ~ 20000を書き込みブザーを鳴らします。

```sh
# echo 0 ~ 20000(Hz) > /dev/rtbuzzer0
echo 440 > /dev/rtbuzzer0
echo 0 > /dev/rtbuzzer0
```

### LED x4 (Output)

Write 1/0 to `/dev/rtled0` ~ `/dev/rtled3` to turn on/off the LEDs.

`/dev/rtled0` ~ `/dev/rtled3` に1/0を書き込みLEDを点灯/消灯します。

```sh
# echo 0(OFF) or 1(ON) > /dev/rtled[0,1,2,3]
echo 1 > /dev/rtled0
echo 0 > /dev/rtled1
```

### Motor enable (Output)

Write 1/0 to `/dev/rtmotoren0` to enable/disable motors control.

`/dev/rtmotoren0` に 1/0 を書き込みモータ操作を有効/無効にします。

```sh
# echo 0(disable) or 1(enable) > /dev/rtmotoren0
echo 1 > /dev/rtmotoren0
```

### PWM frequency for left/right motor driver (Output)

Write 0 ~ ±10000 to `/dev/rtmotor_raw_l0` or `/dev/rtmotor_raw_r0` to set PWM frequency for motor drivers.

※ 0 ~ ±4 Hz will be reset to 0 Hz.

`/dev/rtmotor_raw_l0` または `/dev/rtmotor_raw_r0` に 0 ~ ±10000 を書き込み、モータドライバへのPWM周波数を設定します。

※ 0 ~ ±4 Hzは0Hzへリセットされます

```sh
# echo 0 ~ ±10000(Hz) > /dev/rtmotor_raw_[l0, r0]
echo 1 > /dev/rtmotoren0
echo 400 > /dev/rtmotor_raw_l0
```

### PWM frequencies and drive duration (Output)

Write left and right PWM frequencies and drive duration to `/dev/rtmotor0` to drive both motors.

`/dev/rtmotor0`に左右のPWM周波数と動作時間を書き込み、左右のモータを回します。

```sh
# echo [left_freq Hz] [right_freq Hz] [duration ms] > /dev/rtmotor0
echo 1 > /dev/rtmotoren0
echo 400 800 1000 > /dev/rtmotor0
```

### Pulse counter x2 (Input/Output)

Read `/dev/rtcounter_*` to get pulse counts of PWM for motor drivers or write values to reset counts.

`/dev/rtcounter_*`を読み取りモータドライバへのPWMパルス数を取得します。また、値を書き込みカウントをリセットします。

- unsigned counters : `/dev/rtcounter_l0`, `/dev/rtcounter_r0`
- signed counters : `/dev/rtcounter_l1`, `/dev/rtcounter_r1`

```sh
# cat /dev/rtcounter_[l0, r0]
# Return value: 0 ~ 65565 (counts of PWM pulse)
# cat /dev/rtcounter_[l1, r1]
# Return value: -32767 ~ 32767 (counts of PWM pulse)
cat /dev/rtcounter_l0
 # 1104
echo 0 > /dev/rtcounter_l0
cat /dev/rtcounter_l0
 # 0
```

## その他

その他のよくある質問については[wiki](https://github.com/rt-net/RaspberryPiMouse/wiki#%E3%82%88%E3%81%8F%E3%81%82%E3%82%8B%E8%B3%AA%E5%95%8F)にまとめています。

## 日経Linux連載

連載（Raspberry Piで始めるかんたんロボット製作）で上田氏が書いた
シェルスクリプトは下記にあります。

https://github.com/ryuichiueda/RPiM


## License

This repository except for `SampleProgram` directory is licensed under the [GPL-2.0-only](https://spdx.org/licenses/GPL-2.0-only.html) License, see [LICENSE](./LICENSE).

`SampleProgram` directory is licensed under the Apache 2.0 License, see [SampleProgram / LICENSE](./SampleProgram/LICENSE).

このリポジトリは`SampleProgram`ディレクトリを除き[GPL-2.0-only](https://spdx.org/licenses/GPL-2.0-only.html)ライセンスで公開されています。詳細は[LICENSE](./LICENSE)を確認してください。

`SampleProgram`ディレクトリは[Apache-2.0](https://spdx.org/licenses/Apache-2.0.html)ライセンスで公開されています。詳細は[SampleProgram / LICENSE](./SampleProgram/LICENSE)を確認してください。

### Includings

This repository contains the code of the repository shown below.

このリポジトリは以下に示すリポジトリのコードを一部含みます。

* [take-iwiw/DeviceDriverLesson](https://github.com/take-iwiw/DeviceDriverLesson)
  * GPL/BSD License
* [mcp3204.c in Raspberry Piで学ぶARMデバイスドライバープログラミング](http://www.socym.co.jp/support/s-940#ttlDownload)
  * GPL v2 License
* [RPi-Distro/raspi-gpio](https://github.com/RPi-Distro/raspi-gpio)
  * The 3-Clause BSD License
