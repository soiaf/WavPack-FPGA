/* tjpgdcnf.h -- TJpgDec's configuration for the Tang player firmware's album covers (cover.c). TJpgDec R0.03 w/patch1 (ChaN,
 * free software, see tjpgd.c), copied from the Bouffalo SDK's components/graphics/TJpgDec (whose copy adds the
 * TJPGDEC_ATTRIBUTE_* placement macros, empty here). */
#define TJPGDEC_ATTRIBUTE_CODE
#define TJPGDEC_ATTRIBUTE_DATA
#define JD_SZBUF        512     /* the input buffer */
#define JD_FORMAT       0       /* RGB888 out */
#define JD_USE_SCALE    1       /* 1/2, 1/4, 1/8 while decoding */
#define JD_TBLCLIP      1
#define JD_FASTDECODE   1       /* 32-bit barrel shifter; no Huffman table (keeps the work area at ~3.5 KB) */
#define JD_YUV444_MODE  0       /* (the Bouffalo copy's addition: 1 = YCbCr out instead of RGB) */
