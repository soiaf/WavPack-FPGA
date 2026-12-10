# covertest: the album cover decoder (../components/wavplayer/cover.c) on the PC

The device uses the ESP32-S3 ROM's TJpgDec; on the PC the same decoder in its R0.03 form (ChaN, as in Espressif's esp_jpeg,
Apache-2.0: not copied here). Get `tjpgd.c` and `tjpgd.h` from https://github.com/espressif/idf-extra-components
(`esp_jpeg/tjpgd/`) into this folder (`tjpgdcnf.h` here sets the ROM's configuration), then:

    gcc -O2 -Wall -fsanitize=address,undefined -I. -I../components/wavplayer -o covertest main.c ../components/wavplayer/cover.c tjpgd.c
    python3 run_tests.py

`covertest FILE [OFFSET LENGTH] OUT.ppm` decodes one cover to a 120 x 120 PPM. run_tests.py (Pillow) checks baseline 4:2:0 /
4:4:4, 1500 / 700 / 500 / 121 / 60 px, non-square (cropped), greyscale, an image embedded at an offset, progressive JPEG and PNG
refused, a truncated file (error, no crash), rows in order and each once, and 300 damaged JPEGs under ASan / UBSan
(overflow reports inside tjpgd.c's IDCT on garbage are TJpgDec's own and ignored). It takes one or two of your own covers
(`python3 run_tests.py COVER.jpg [COVER2.jpg]`): they are decoded as they are, and the first is the source of the generated cases.
