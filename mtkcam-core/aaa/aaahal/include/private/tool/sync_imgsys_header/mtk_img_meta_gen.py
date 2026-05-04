'''
Created on 2020/8/18

@author: Frederic Chen
'''

import sys, getopt
import os

OUT_3A_DRV_CORE          = 'drv_core/mtk_img_3a_user_H'
OUT_REGMAP_DRV_CORE      = 'drv_core/mtk_img_reg_user_H'
OUT_METABUF_DRV_CORE     = 'drv_core/mtk_img_metabuf_H'
OUT_RAW_REG_DRV_CORE     = 'drv_core/cam_raw_register_H'

OUT_3A_DRV_HWCORE        = 'drv_hwcore/mtk_img_3a_user_H'
OUT_REGMAP_DRV_HWCORE    = 'drv_hwcore/mtk_img_reg_user_H'
OUT_METABUF_DRV_HWCORE   = 'drv_hwcore/mtk_img_metabuf_H'
OUT_RAW_REG_DRV_HWCORE   = 'drv_hwcore/cam_raw_register_H'

OUT_3A_ISP_CORE          = 'isp/mtk_img_3a_user_H'
OUT_REGMAP_ISP_CORE      = 'isp/mtk_img_reg_user_H'
OUT_METABUF_ISP_CORE     = 'isp/mtk_img_metabuf_H'
OUT_RAW_REG_ISP_CORE     = 'isp/cam_raw_register_H'

USER_PROTECT_PREFIX     = 'mtk_img_uapi'

TEMPLATE_FILE_DRV_HWCORE  = 'mtk_img-stats-drv-hwcore.template'
TEMPLATE_FILE_DRV_CORE    = 'mtk_img-stats-drv-core.template'
TEMPLATE_FILE_USER        = 'mtk_img-stats-user.template'

TEMPLATE_REG_FILE_DRV_HWCORE  = 'mtk_img-regmap-drv-hwcore.template'
TEMPLATE_REG_FILE_DRV_CORE    = 'mtk_img-regmap-drv-core.template'
TEMPLATE_REG_FILE_USER        = 'mtk_img-regmap-user.template'

TEMPLATE_3A_FILE_DRV_HWCORE  = 'mtk_img-3a-drv-hwcore.template'
TEMPLATE_3A_FILE_DRV_CORE    = 'mtk_img-3a-drv-core.template'
TEMPLATE_3A_FILE_USER        = 'mtk_img-3a-user.template'

TEMPLATE_RAW_REG_FILE_DRV_HWCORE  = 'cam_raw-register-drv-hwcore.template'
TEMPLATE_RAW_REG_FILE_DRV_CORE    = 'cam_raw-register-drv-core.template'
TEMPLATE_RAW_REG_FILE_USER        = 'cam_raw-register-user.template'

MARKER_CONTENT_START    = '##### META CONTENT - START'
MARKER_CONTENT_END      = '##### META CONTENT - END'

META_MAJOR_VERSION_DEFINE   = 'MTK_IMG_META_VERSION_MAJOR'
META_MINOR_VERSION_DEFINE   = 'MTK_IMG_META_VERSION_MINOR'
META_PLATFORM_NAME_DEFINE   = 'MTK_IMG_META_PLATFORM_NAME'
META_CHIP_NAME_DEFINE       = 'MTK_IMG_META_CHIP_NAME'

class MetaVersionInfo:
    def __init__(self, majorVersion, minorVersion, platform, chip):
        self.majorVersion = majorVersion
        self.minorVersion = minorVersion
        self.platform = platform
        self.chip = chip

    def toVersionMacro(self):
        verMacroStr = "";
        verMacroStr += '\n#define ' + META_MAJOR_VERSION_DEFINE + ' ' + str(self.majorVersion) + '\n'
        verMacroStr += '#define ' + META_MINOR_VERSION_DEFINE + ' ' + str(self.minorVersion) + '\n'
        verMacroStr += '#define ' + META_PLATFORM_NAME_DEFINE + ' "' + self.platform + '"\n'
        if not chip is None:
            verMacroStr += '#define ' + META_CHIP_NAME_DEFINE + ' "' + self.chip + '"\n'

        return verMacroStr

    def toVersionComment(self):
        verCommentStr = "";

        verCommentStr += '\n/**'
        verCommentStr += '\n * This regmap is for the following version'
        verCommentStr += '\n *'
        verCommentStr += '\n * ' + META_MAJOR_VERSION_DEFINE + ': ' + str(self.majorVersion)
        verCommentStr += '\n * ' + META_MINOR_VERSION_DEFINE + ': ' + str(self.minorVersion)
        verCommentStr += '\n * ' + META_PLATFORM_NAME_DEFINE + ': ' + self.platform
        if not chip is None:
            verCommentStr += '\n * ' + META_CHIP_NAME_DEFINE + ': ' + self.chip
        verCommentStr += '\n */\n'

        return verCommentStr

##############################################################
# Read the reg source file of the meta structure
##############################################################
def readRegSrc(srcFile, allLines):
    fIn = file(srcFile)

    for line in fIn.readlines():
        allLines.append(line.rstrip())

    return

##############################################################
# Create Reg structure with protected fields
##############################################################
def createPrivateRegHeader(destFile, templateFile, allLines, prefix, versionInfo, write_macro):
    tool_path = os.path.dirname(os.path.abspath(__file__))
    templateFile = os.path.join(tool_path, templateFile)

    fout = open(destFile, 'wb')
    fTemplate = file(templateFile)

    writePrivateContent = False

    for line in fTemplate.readlines():

    # Start parsing
        buf = line.rstrip();

        if (buf.startswith(MARKER_CONTENT_START)):
            writePrivateContent = True
        elif (buf.startswith(MARKER_CONTENT_END)):
            writePrivateContent = False

        if (writePrivateContent is True and buf.startswith(MARKER_CONTENT_START)):
            for contentLine in allLines:
                lineToWrite = contentLine
                if contentLine.strip().startswith('struct ') and contentLine.endswith('{'):
                    lineToWrite = contentLine.replace('struct regmap_', 'struct ' + prefix + '_regmap_')
                fout.write(lineToWrite + '\n')

        if writePrivateContent is False:
            if buf.startswith(MARKER_CONTENT_END):
                if write_macro:
                    fout.write(versionInfo.toVersionMacro())
                else:
                    fout.write(versionInfo.toVersionComment())
            else:
                fout.write(buf + '\n')

    return

def createPrivateRegHeaderWithoutVersion(destFile, templateFile, allLines, prefix):
    tool_path = os.path.dirname(os.path.abspath(__file__))
    templateFile = os.path.join(tool_path, templateFile)

    fout = open(destFile, 'wb')
    fTemplate = file(templateFile)

    writePrivateContent = False

    for line in fTemplate.readlines():

    # Start parsing
        buf = line.rstrip();

        if (buf.startswith(MARKER_CONTENT_START)):
            writePrivateContent = True
        elif (buf.startswith(MARKER_CONTENT_END)):
            writePrivateContent = False

        if (writePrivateContent is True and buf.startswith(MARKER_CONTENT_START)):
            for contentLine in allLines:
                lineToWrite = contentLine
                if contentLine.strip().startswith('struct ') and contentLine.endswith('{'):
                    lineToWrite = contentLine.replace('struct regmap_', 'struct ' + prefix + '_regmap_')
                fout.write(lineToWrite + '\n')

        if writePrivateContent is False:
            if buf.startswith(MARKER_CONTENT_END):
                pass
            else:
                fout.write(buf + '\n')

    return

def printUsage():
    print("usage: python mtk_cam_meta_gen.py --d [source dir] --v [version] --p [platform] --c [chip] --o [out dir]\n")
    print(" Example:")
    print(" \tpython mtk_cam_meta_gen.py --v 3.4 --p isp6s --c mt6873 --out mt6873")
    print(" \tpython mtk_cam_meta_gen.py --v 3.4 --p isp6s --c mt6885 --out mt6885")


if __name__ == '__main__':

    srcDir = '.'
    statsSrc = 'mtk_img-stats'
    regSrc = 'mtk_img-regmap'
    aaaSrc = 'mtk_img-3a'
    rawSrc = 'cam_raw-register'
    statsSrcFile = None
    regSrcFile = None
    aaaSrcFile = None
    rawSrcFile = None
    version = None
    platform = None
    chip = None
    outDir = None
    majorVersion = 0
    minorVersion = 0

    statsAllLines = []
    regAllLines = []
    aaaAllLines = []
    rawAllLines = []

    try:
        opts, args = getopt.getopt(sys.argv[1:], "d:v:p:c:o", ["dir=", "version=", "platform=", "chip=","out="])
    except getopt.GetoptError:
        printUsage()
        sys.exit(2)

    for opt, arg in opts:
        if opt in ("-d", "--dir"):
            srcDir = arg
        elif opt in ("-v", "--version"):
            version = arg
        elif opt in ("-p", "--platform"):
            platform = arg
        elif opt in ("-c", "--chip"):
            chip = arg
        elif opt in ("-o", "--out"):
            outDir = arg

    if(version is None or platform is None):
        printUsage()
        sys.exit()

    if not platform is None:
        statsSrc = statsSrc + '.' + platform
        regSrc = regSrc + '.' + platform
        aaaSrc = aaaSrc + '.' + platform
        rawSrc = rawSrc + '.' + platform

    if not chip is None:
        statsSrc = statsSrc + '.' + chip
        regSrc = regSrc + '.' + chip
        aaaSrc = aaaSrc + '.' + chip
        rawSrc = rawSrc + '.' + chip

    statsSrc = statsSrc + '.source'
    regSrc = regSrc + '.source'
    aaaSrc = aaaSrc + '.source'
    rawSrc = rawSrc + '.source'
    statsSrcFile = os.path.join(srcDir, statsSrc)
    regSrcFile = os.path.join(srcDir, regSrc)
    aaaSrcFile = os.path.join(srcDir, aaaSrc)
    rawSrcFile = os.path.join(srcDir, rawSrc)

    if not os.path.isfile(statsSrcFile):
        print("Error! input file " +" doesn't exist: " + statsSrcFile)
        printUsage()
        sys.exit()

    if not os.path.isfile(regSrcFile):
        print("Error! input file " + " doesn't exist: " + regSrcFile)
        printUsage()
        sys.exit()

    if not os.path.isfile(aaaSrcFile):
        print("Error! input file " + " doesn't exist: " + aaaSrcFile)
        printUsage()
        sys.exit()

    if not os.path.isfile(rawSrcFile):
        print("Error! input file " + " doesn't exist: " + rawSrcFile)
        printUsage()
        sys.exit()

    print("Camsys Meta Header version: " + version)
    versionParts =   version.split(".")

    if len(versionParts) < 2:
        print("Wrong version string, must [major].[minor]")
        sys.exit()

    majorVersion = int(versionParts[0])
    minorVersion = int(versionParts[1])
    versionInfo = MetaVersionInfo(majorVersion, minorVersion, platform, chip)


    print("- Load stat source file from " + statsSrcFile + " for " + "version " + version)
    readRegSrc(statsSrcFile, statsAllLines)

    print("- Load aaa source file from " + aaaSrcFile)
    readRegSrc(aaaSrcFile, aaaAllLines)

    print("- Load reg source file from " + regSrcFile)
    readRegSrc(regSrcFile, regAllLines)

    print("- Load raw source file from " + rawSrcFile)
    readRegSrc(rawSrcFile, rawAllLines)

    if outDir is None:
        outDir = '.'

    # Drv hwcore
    out_metabuf_file_drv_hwcore = os.path.join(outDir, OUT_METABUF_DRV_HWCORE)
    out_reg_file_drv_hwcore = os.path.join(outDir, OUT_REGMAP_DRV_HWCORE)
    out_3a_file_drv_hwcore = os.path.join(outDir, OUT_3A_DRV_HWCORE)
    out_raw_reg_file_drv_hwcore = os.path.join(outDir, OUT_RAW_REG_DRV_HWCORE)

    createPrivateRegHeader(out_metabuf_file_drv_hwcore, TEMPLATE_FILE_DRV_HWCORE, statsAllLines, USER_PROTECT_PREFIX, versionInfo, True)
    print("- Created " + out_metabuf_file_drv_hwcore + " from " + TEMPLATE_FILE_DRV_HWCORE)

    createPrivateRegHeader(out_reg_file_drv_hwcore, TEMPLATE_REG_FILE_DRV_HWCORE, regAllLines, USER_PROTECT_PREFIX, versionInfo, False)
    print("- Created " + out_reg_file_drv_hwcore + " from " + TEMPLATE_REG_FILE_DRV_HWCORE)

    createPrivateRegHeader(out_3a_file_drv_hwcore, TEMPLATE_3A_FILE_DRV_HWCORE, aaaAllLines, USER_PROTECT_PREFIX, versionInfo, False)
    print("- Created " + out_3a_file_drv_hwcore + " from " + TEMPLATE_3A_FILE_DRV_HWCORE)

    createPrivateRegHeaderWithoutVersion(out_raw_reg_file_drv_hwcore, TEMPLATE_RAW_REG_FILE_DRV_HWCORE, rawAllLines, USER_PROTECT_PREFIX)
    print("- Created " + out_raw_reg_file_drv_hwcore + " from " + TEMPLATE_RAW_REG_FILE_DRV_HWCORE)

    # Drv core
    out_metabuf_file_drv_core = os.path.join(outDir, OUT_METABUF_DRV_CORE)
    out_reg_file_drv_core = os.path.join(outDir, OUT_REGMAP_DRV_CORE)
    out_3a_file_drv_core = os.path.join(outDir, OUT_3A_DRV_CORE)
    out_raw_reg_file_drv_core = os.path.join(outDir, OUT_RAW_REG_DRV_CORE)

    createPrivateRegHeader(out_metabuf_file_drv_core, TEMPLATE_FILE_DRV_CORE, statsAllLines, USER_PROTECT_PREFIX, versionInfo, True)
    print("- Created " + out_metabuf_file_drv_core + " from " + TEMPLATE_FILE_DRV_CORE)

    createPrivateRegHeader(out_reg_file_drv_core, TEMPLATE_REG_FILE_DRV_CORE, regAllLines, USER_PROTECT_PREFIX, versionInfo, False)
    print("- Created " + out_reg_file_drv_core + " from " + TEMPLATE_REG_FILE_DRV_CORE)

    createPrivateRegHeader(out_3a_file_drv_core, TEMPLATE_3A_FILE_DRV_CORE, aaaAllLines, USER_PROTECT_PREFIX, versionInfo, False)
    print("- Created " + out_3a_file_drv_core + " from " + TEMPLATE_3A_FILE_DRV_CORE)

    createPrivateRegHeaderWithoutVersion(out_raw_reg_file_drv_core, TEMPLATE_RAW_REG_FILE_DRV_CORE, rawAllLines, USER_PROTECT_PREFIX)
    print("- Created " + out_raw_reg_file_drv_core + " from " + TEMPLATE_RAW_REG_FILE_DRV_CORE)

    # ISP
    out_metabuf_file_user = os.path.join(outDir, OUT_METABUF_ISP_CORE)
    out_reg_file_user = os.path.join(outDir, OUT_REGMAP_ISP_CORE)
    out_3a_file_user = os.path.join(outDir, OUT_3A_ISP_CORE)
    out_raw_reg_file_user = os.path.join(outDir, OUT_RAW_REG_ISP_CORE)

    createPrivateRegHeader(out_metabuf_file_user, TEMPLATE_FILE_USER, statsAllLines, USER_PROTECT_PREFIX, versionInfo, True)
    print("- Created " + out_metabuf_file_user + " from " + TEMPLATE_FILE_USER)

    createPrivateRegHeader(out_reg_file_user, TEMPLATE_REG_FILE_USER, regAllLines, USER_PROTECT_PREFIX, versionInfo, False)
    print("- Created " + out_reg_file_user + " from " + TEMPLATE_REG_FILE_USER)

    createPrivateRegHeader(out_3a_file_user, TEMPLATE_3A_FILE_USER, aaaAllLines, USER_PROTECT_PREFIX, versionInfo, False)
    print("- Created " + out_3a_file_user + " from " + TEMPLATE_3A_FILE_USER)

    createPrivateRegHeaderWithoutVersion(out_raw_reg_file_user, TEMPLATE_RAW_REG_FILE_USER, rawAllLines, USER_PROTECT_PREFIX)
    print("- Created " + out_raw_reg_file_user + " from " + TEMPLATE_RAW_REG_FILE_USER)