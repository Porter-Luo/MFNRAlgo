import json
import os
import re
import sys
from argparse import ArgumentParser
from collections import OrderedDict # should use before python 3.6
from os.path import abspath, join

def write_json(data, filename, indent=4):
    with open(filename,"w") as f:
        json.dump(data, f, indent=indent)
    print("[Log] | D | [write_json] Finished writing json file :", filename)

def read_file(file):
    print("[Log] | D | [read_file] Read file :", file)
    with open(file, "r") as f:
        all_lines = f.readlines()
    return all_lines

def parse_address_list(dir_hw_address_list):
    print("[Log] | D | [parse_address_list] address_list file:", dir_hw_address_list)
    all_lines = read_file(dir_hw_address_list)
    dict_address = {}

    for line in all_lines:
        line = line.strip()
        if line.find("-") == -1:
            address, reg_name = line.split(",")
            dict_address.setdefault(reg_name, [address, []])
        else:
            bit_end, bit_start, field_name = line.split(",")
            dict_address[reg_name][-1].append([field_name, int(bit_start), int(bit_end.strip("-"))])
    print("[Log] | D | [parse_address_list] End")
    return dict_address

def get_header_abspath_list(folder):
    print("[Log] | D | [get_header_abspath_list] Get header files below folder:", folder)
    for root, _, files in os.walk(folder):
        header_list = [join(abspath(root), file) for file in files if (".h" in file)]
    print("[Log] | D | [get_header_abspath_list] List of header:", header_list)
    return header_list

def get_cam_raw_abspath(folder):
    for root, _, files in os.walk(folder):
        header_list = [join(abspath(root), file) for file in files if ("cam_" in file and ".h" in file)]
        if len(header_list) > 0:
            cam_raw_file = header_list[0]
            print("[Log] | D | [get_cam_raw_abspath] cam_raw:", cam_raw_file)
        else:
            cam_raw_file = ""
            print("[Log] | E | [get_cam_raw_abspath] Fail to find cam_raw_register.h")
    return cam_raw_file

class Path:
    def __init__(self, pass_num):
        if pass_num == "p1":
            self.hw_address_list = os.path.join(root_path, platform, "json", "hw_address_list.txt")
        elif pass_num == "p1w":
            self.hw_address_list = os.path.join(root_path, platform, "json", "hw_address_list_w.txt")
        elif pass_num == "p2":
            self.hw_address_list = os.path.join(root_path, platform, "json", "hw_address_list.txt")
        self.cam_raw_path = os.path.join(root_path, platform, "all")
        self.set_include_header_path(pass_num)
        self.set_gen_offset_c(pass_num)

    def set_include_header_path(self, pass_num):
        if pass_num == "p1":
            self.include_headr_path = os.path.join(root_path, platform, "camsys")
        elif pass_num == "p1w":
            self.include_headr_path = os.path.join(root_path, platform, "camsys")
        elif pass_num == "p2":
            self.include_headr_path = os.path.join(root_path, platform, "imgsys")

    def set_gen_offset_c(self, pass_num):
        if pass_num == "p1":
            self.include_headr = r"camsys/mtk_cam_metabuf.h"
            self.main_struct_name = r"mtk_cam_uapi_meta_raw_stats_cfg"
            self.out_offset_cfg_name = r"p1_offset.cfg"
        elif pass_num == "p1w":
            self.include_headr = r"camsys/mtk_cam_metabuf.h"
            self.main_struct_name = r"mtk_cam_uapi_meta_raw_stats_w_cfg"
            self.out_offset_cfg_name = r"p1w_offset.cfg"
        elif pass_num == "p2":
            self.include_headr = r"imgsys/mtk_img_metabuf.h"
            self.main_struct_name = r"mtk_img_uapi_meta_raw_stats_cfg"
            self.out_offset_cfg_name = r"p2_offset.cfg"

class PatternRule:
    def __init__(self, pass_num):
        self.set_meta_stats_cfg_boundary(pass_num)
        self.set_header_version_keyword(pass_num)
        self.set_re_pattern_category()
        self.set_re_pattern_common()

    def set_meta_stats_cfg_boundary(self, pass_num):
        if pass_num == "p1":
            self.meta_stats_cfg_start = "struct mtk_cam_uapi_meta_raw_stats_cfg {"
            self.meta_stats_cfg_end = "};"
            self.struct_prot_head = "struct  *mtk_cam_uapi_prot *{"
            self.struct_prot_tail = "} prot;"

        elif pass_num == "p1w":
            self.meta_stats_cfg_start = "struct mtk_cam_uapi_meta_raw_stats_w_cfg {"
            self.meta_stats_cfg_end = "};"
            self.struct_prot_head = "struct  *mtk_cam_uapi_w_prot *{"
            self.struct_prot_tail = "} prot;"

        elif pass_num == "p2":
            self.meta_stats_cfg_start = "struct mtk_img_uapi_meta_raw_stats_cfg {"
            self.meta_stats_cfg_end = "};"
            self.struct_prot_head = "struct  *mtk_img_uapi_prot *{"
            self.struct_prot_tail = "} prot;"

    def set_header_version_keyword(self, pass_num):
        if pass_num == "p1":
            self.major_version = "#define MTK_CAM_META_VERSION_MAJOR"
            self.minor_version = "#define MTK_CAM_META_VERSION_MINOR"

        if pass_num == "p1w":
            self.major_version = "#define MTK_CAM_META_VERSION_MAJOR"
            self.minor_version = "#define MTK_CAM_META_VERSION_MINOR"

        elif pass_num == "p2":
            self.major_version = "#define MTK_IMG_META_VERSION_MAJOR"
            self.minor_version = "#define MTK_IMG_META_VERSION_MINOR"

    def set_re_pattern_category(self):
        self.element_member = r"__[a-zA-Z]+([0-9]+) +([\[\]\w]+);( +[\/\*]+([^*]+)[\/\*]+)?"
        self.struct_member = r"struct\s+(\w+)\s+([\[\]\w]+);(\s*[\/\*]+(\s+0x[0-9a-zA-Z]{8}\s+)[\/\*]+)?"
        self.struct_REG = r"(REG_\w+)\s+([\[\]\w]+);(\s+[\/\*]+([^*]+)[\/\*]+)?"

    def set_re_pattern_common(self):
        self.define = r"#define \s*(\w+) \s*\("

def find_define_value_version(all_header_contents, keyword):
    for line in all_header_contents:
        if line.find(keyword) != -1:
            return line.split()[-1].strip()
    return ""

def get_header_version(all_header_contents, pattern):
    major_version = find_define_value_version(all_header_contents, pattern.major_version)
    minor_version = find_define_value_version(all_header_contents, pattern.minor_version)
    try:
        version = int(major_version) * 1000 + int(minor_version)
        print("[Log] | D | [get_header_version] version from header file:", str(version))
        return str(version)
    except ValueError:
        print("[Log] | E | [get_header_version] Fail to get version from header file.")
        return "INVALID_VERSION"

def get_address_info(member_name):
    global dict_address
    try:
        address, field_list = dict_address[member_name]
        return address, field_list
    except KeyError:
        return ["0x00000000", []]

def get_define_dict(lines):
    DEFINE_NAME = 1
    define_dict = {"":[]}
    define_name = ""
    pattern_define_start = r"#define \s*(\w+) \s*\("
    pattern_define_end = r"\)"
    for line in lines:
        match_define_start = re.search(pattern_define_start, line)
        match_define_end = re.search(pattern_define_end, line)
        if match_define_start:
            define_name = match_define_start.group(DEFINE_NAME)
            define_dict.setdefault(define_name, line.strip().strip("\\"))
            if match_define_end:
                define_name = ""
            else:
                pass
        elif match_define_end:
            define_dict[define_name] += (line.strip())
            define_name = ""

    define_dict.pop("")
    return define_dict


# ## parse all struct
def is_braces_head(line):
    if re.search("{", line):
        if "//" not in line.split("{")[0] and "/*" not in line.split("{")[0]:
            return True
    return False

def is_braces_tail(line):
    if re.search("}", line):
        if "//" not in line.split("{")[0] and "/*" not in line.split("{")[0]:
            return True
    return False

def detect_braces_layer(line, braces_layer):
    if is_braces_head(line):
        braces_layer += 1
    if is_braces_tail(line): # maybe {} in one line, not use elif
        braces_layer -= 1
    return braces_layer

def get_struct_type_name(line):
    pattern_struct_type_start = r"struct ([^\s]+) *{"
    TYPE = 1
    match = re.search(pattern_struct_type_start, line)
    if match:
        return match.group(TYPE)
    else:
        return ""

def parse_all_struct(lines):
    struct_dict = {"":[]}
    struct_layer_count = 0
    struct_def = ""
    for line in lines:
        struct_layer_count = detect_braces_layer(line, struct_layer_count)
        if struct_layer_count < 2:

            if is_braces_head(line):
                struct_def = get_struct_type_name(line)
                struct_dict.setdefault(struct_def, [line])
            elif is_braces_tail(line) and struct_layer_count == 0:
                struct_dict[struct_def].append(line)
                struct_def = ""
            else:
                struct_dict[struct_def].append(line)
        else:
            struct_dict[struct_def].append(line)
    return struct_dict


# ## Classifier
def detect_struct_prot(line, is_struct_prot):
    global pattern

    if re.search(pattern.struct_prot_head, line):
        is_struct_prot = 1
    elif re.search(pattern.struct_prot_tail, line):
        is_struct_prot = 0
    else:
        pass
    return is_struct_prot

def get_array_size(size_string):
    try:
        return int(size_string)

    except ValueError:
        eval_string = ""
        for string in size_string.split("]["):
            if re.search("[a-zA-Z]", string):
                eval_string += find_define_value(string) + "*"
            else:
                eval_string += string + "*"
        return eval(eval_string[:-1])

def find_define_value(string):
    global define_dict
    try:
        define_string = define_dict[string]
        pattern_define = r"#define \s*(\w+) \s*\(([\d\+\-\*\/\(\) ]+)\)"
        eval_string = re.search(pattern_define, define_string).group(2)
        return str(eval(eval_string))
    except KeyError:
        print("[Log] | E | find_define_value | Fail to find define.", string)
        return ""
    except ValueError:
        print("[Log] | E | find_define_value | Multi-layer define.", string)
        return ""

def UnfoldNDimArray(line):
    array_dim = len(re.findall(r"\[\w+\]", line))
    list_array_size = [get_array_size(l[1:-1]) for l in list(re.findall(r"\[\w+\]", line))]
    return array_dim, list_array_size

def connect_incomplete_lines(lines):
    """
    Note: 1. Connect incomplete lines (";" not in line)
          2. Replace incomplete line's "\n" to a space " ".

    Argv:
        lines (List): input lines"

    Return:
        out_lines (List): The list of processed lines, each line has semicolon.
    """
    out_lines = []
    temp_str = ""
    for line in lines:
        temp_str += line.replace("\n", "")

        if ";" not in temp_str:
            continue

        else: # ";" in temp_str:
            out_lines.append(temp_str)
            temp_str = ""

    return out_lines

# ## Main parsing
def main_re_search(line, last_is_struct_prot):
    global pattern
    table_unfolde_threshold = 10000

    # Enum_match
    SIZE = 1
    TYPE_NAME = 1
    MEMBER_NAME = 2

    is_struct_prot = detect_struct_prot(line, last_is_struct_prot)

    if re.search(pattern.element_member, line): # example : "__s8   bpc_r1_enable"
        match = re.search(pattern.element_member, line)
        size = match.group(SIZE)
        member_name = match.group(MEMBER_NAME)

        if is_struct_prot == 0:
            re_label = 0
        elif is_struct_prot == 1:
            re_label = 4

        # Is member_name array:
        if len(re.findall(r"\[\w+\]", member_name)) >= 1: # EX :       __u8 table[MTK_CAM_BPCI_TABLE_SIZE];
            match_array = re.search(r"\[[\w\[\]]+\]", member_name).group(0)
            array_size = get_array_size(match_array.strip("[]"))

            if array_size >= table_unfolde_threshold: # table no need unfold
                size_ = int(size) * int(array_size)
                return [[re_label, is_struct_prot], [member_name, str(size_)]]

            elif array_size < table_unfolde_threshold: # table need to unfold
                temp_list = []
                if len(re.findall(r"\[\w+\]", member_name)) == 1: # 1 dim array
                    dim, dim_size = UnfoldNDimArray(member_name)
                    for i in range(dim_size[0]):
                        member_name = re.sub(r"\[\w+\]","[{}]".format(i), member_name)
                        temp_list.append([[re_label, is_struct_prot], [member_name, size]])

                elif len(re.findall(r"\[\w+\]", member_name)) == 2: # 2 dim array
                    dim, dim_size = UnfoldNDimArray(member_name)
                    for dim_1 in range(dim_size[0]):
                        for dim_2 in range(dim_size[1]):
                            member_name = member_name.split("[")[0] + "[{}][{}]".format(dim_1, dim_2)
                            temp_list.append([[re_label, is_struct_prot], [member_name, size]])
                return temp_list

        return [[re_label, is_struct_prot], [member_name, str(size)]]

    elif re.search(pattern.struct_member, line): # example : "struct mtk_cam_uapi_regmap_raw_flc flc_r1;"
        match = re.search(pattern.struct_member, line)
        type_name = match.group(TYPE_NAME)
        member_name = match.group(MEMBER_NAME)

        if is_struct_prot == 0:
            re_label = 1
        elif is_struct_prot == 1:
            re_label = 5

        # Is member_name array:
        if len(re.findall(r"\[\w+\]", member_name)) >= 1: # are array type in mamber_name
            match_array = re.search(r"\[[\w\[\]]+\]", member_name).group(0)
            array_size = get_array_size(match_array[1:-1])
            temp_list = []
            if len(re.findall(r"\[\w+\]", member_name)) == 1: # 1 dim array
                _, dim_size = UnfoldNDimArray(member_name)
                for i in range(dim_size[0]):
                    member_name = re.sub(r"\[\w+\]","[{}]".format(i), member_name)
                    temp_list.append([[re_label, is_struct_prot], [member_name, type_name]])
                return temp_list

            elif len(re.findall(r"\[\w+\]", member_name)) == 2: # 2 dim array
                _, dim_size = UnfoldNDimArray(member_name)
                for dim_1 in range(dim_size[0]):
                    for dim_2 in range(dim_size[1]):
                        member_name = member_name.split("[")[0] + "[{}][{}]".format(dim_1, dim_2)
                        temp_list.append([[re_label, is_struct_prot], [member_name, type_name]])
                return temp_list

            for i in range(int(array_size)):
                member_name = re.search(pattern.struct_member, line).group(2).replace("[{}]".format(array_size), "[{}]".format(str(i)))
                temp_list.append([[re_label, is_struct_prot], [member_name, type_name]])
            return temp_list

        return [[re_label, is_struct_prot], [member_name, type_name]]

    elif re.search(pattern.struct_REG, line):
        match = re.search(pattern.struct_REG, line)
        type_name = match.group(TYPE_NAME)
        member_name = match.group(MEMBER_NAME)
        size = 32 # Reg is 32 bit

        if is_struct_prot == 0:
            re_label = 2
        elif is_struct_prot == 1:
            re_label = 6

        # Is member_name array:
        if len(re.findall(r"\[\w+\]", member_name)) >= 1: # array type in mamber_name
            match_array = re.search(r"\[[\w\[\]]+\]", member_name).group(0)
            array_size = get_array_size(match_array[1:-1])
            if array_size >= table_unfolde_threshold: # table no need unfold
                size_ = int(size) * int(array_size)
                member_name = member_name
                return [[re_label, is_struct_prot], [member_name, type_name]]

            elif array_size < table_unfolde_threshold: # table need to unfold
                temp_list = []
                if len(re.findall(r"\[\w+\]", member_name)) == 1: # 1 dim array
                    _, dim_size = UnfoldNDimArray(member_name)
                    for i in range(dim_size[0]):
                        member_name = re.sub(r"\[\w+\]","[{}]".format(i), member_name)
                        temp_list.append([[re_label, is_struct_prot], [member_name, type_name]])
                    return temp_list

                elif len(re.findall(r"\[\w+\]", member_name)) == 2: # 2 dim array
                    _, dim_size = UnfoldNDimArray(member_name)
                    for dim_1 in range(dim_size[0]):
                        for dim_2 in range(dim_size[1]):
                            member_name = member_name.split("[")[0] + "[{}][{}]".format(dim_1, dim_2)
                            temp_list.append([[re_label, is_struct_prot], [member_name, type_name]])
                    return temp_list

        return [[re_label, is_struct_prot], [member_name, type_name]]

def main_classifier(lines):
    global struct_dict
    out_data = []
    is_struct_prot = 0

    # match_line enum
    LABEL = 0
    DATA = 1
    # LABEL enum
    CATEGORY = 0
    IS_STRUCT_PROT = 1
    # DATA enum
    ## element (__u / __s)
    MEMBER_NAME = 0
    SIZE = 1
    ## type (struct / REG_R)
    MEMBER_NAME = 0
    TYPE_NAME = 1

    for line in lines:
        match_line = main_re_search(line, is_struct_prot)
        if match_line == None:
            is_struct_prot = detect_struct_prot(line, is_struct_prot)
            continue

        if type(match_line[0][0]) != list:
            """ example :
                [[0, 0], ['meta_size', '32']]
                [[1, 0], ['sensor_param', 'mtk_img_uapi_sensor_param']]
                [[2, 0], ['BPC_BPC_FUNC_CON', 'REG_R_BPC_BPC_FUNC_CON']]

                [[4, 1], ['drzh2n_d1_tuning_enable', '8']]
                [[5, 1], ['rzh4n6t_p1b', 'mtk_img_uapi_regmap_raw_rzh4n6t']]
            """

            is_struct_prot = match_line[LABEL][IS_STRUCT_PROT]

            if match_line[LABEL][CATEGORY] % 4 == 0: # [[0, 0], ['meta_size', '32']]
                member_name = match_line[DATA][MEMBER_NAME]
                size = match_line[DATA][SIZE]

                if is_struct_prot == 1:
                    out_data.append(["prot." + member_name, size])
                else:
                    out_data.append([member_name, size])

            elif match_line[LABEL][CATEGORY] % 4 == 1: # [[1, 0], ['sensor_param', 'mtk_img_uapi_sensor_param']]
                member_name = match_line[DATA][MEMBER_NAME]
                type_name = match_line[DATA][TYPE_NAME]

                block_ = struct_dict[type_name]
                block_ = connect_incomplete_lines(block_)

                if is_struct_prot == 1:
                    out_data.append(["prot." + member_name, block_])
                else:
                    out_data.append([member_name, block_])

            elif match_line[LABEL][CATEGORY] % 4 == 2: # [[2, 0], ['BPC_BPC_FUNC_CON', 'REG_R_BPC_BPC_FUNC_CON']]
                member_name = match_line[DATA][MEMBER_NAME]
                type_name = match_line[DATA][TYPE_NAME]

                if is_struct_prot == 1:
                    out_data.append(["prot." + member_name, type_name])
                else:
                    out_data.append([member_name, type_name])

        elif type(match_line[0][0]) == list:
            match_lines = match_line
            """ when match_line[0][0] is a list :
                [[1, ['pixel_hist_win_cfg_le[0]', 'mtk_cam_uapi_ae_hist_cfg']],
                 [1, ['pixel_hist_win_cfg_le[1]', 'mtk_cam_uapi_ae_hist_cfg']],
                 [1, ['pixel_hist_win_cfg_le[2]', 'mtk_cam_uapi_ae_hist_cfg']],
                 [1, ['pixel_hist_win_cfg_le[3]', 'mtk_cam_uapi_ae_hist_cfg']],
                 [1, ['pixel_hist_win_cfg_le[4]', 'mtk_cam_uapi_ae_hist_cfg']],
                 [1, ['pixel_hist_win_cfg_le[5]', 'mtk_cam_uapi_ae_hist_cfg']]]

                [[[4, 1], ['dm_t1_tuning_enable[0]', '8']],
                 [[4, 1], ['dm_t1_tuning_enable[1]', '8']],
                 [[4, 1], ['dm_t1_tuning_enable[2]', '8']],
                 [[4, 1], ['dm_t1_tuning_enable[3]', '8']],
                 [[4, 1], ['dm_t1_tuning_enable[4]', '8']]]
            """
            for match_line in match_lines:
                if match_line == None: continue

                is_struct_prot = match_line[LABEL][IS_STRUCT_PROT]

                if match_line[LABEL][CATEGORY] % 4 == 0:
                    member_name = match_line[DATA][MEMBER_NAME]
                    size = match_line[DATA][SIZE]

                    if is_struct_prot == 1:
                        out_data.append(["prot." + member_name, size])
                    else:
                        out_data.append([member_name, size])

                elif match_line[LABEL][CATEGORY] % 4 == 1:
                    member_name = match_line[DATA][MEMBER_NAME]
                    type_name = match_line[DATA][TYPE_NAME]

                    block_ = struct_dict[type_name]
                    block_ = connect_incomplete_lines(block_)

                    if is_struct_prot == 1:
                        out_data.append(["prot." + member_name, block_])
                    else:
                        out_data.append([member_name, block_])

                elif match_line[LABEL][CATEGORY] % 4 == 2:
                    member_name = match_line[DATA][MEMBER_NAME]
                    type_name = match_line[DATA][TYPE_NAME]

                    if is_struct_prot == 1:
                        out_data.append(["prot." + member_name, type_name])
                    else:
                        out_data.append([member_name, type_name])

        is_struct_prot = detect_struct_prot(line, is_struct_prot)

    return out_data

def main_parsig(lines):
    result_list = []
    MEMBER_NAME = 0
    SIZE = 1
    TYPE_NAME = 1

    classified_result = main_classifier(lines)
    for result in classified_result:
        if type(result[TYPE_NAME]) == str: # => means element ['ae_awb_enable', '8'] or ['TCY_TC_G1', 'REG_R_TCY_TC_G1']
            member_name = result[MEMBER_NAME]
            size = str(result[SIZE])
            result_list.append([member_name, size])
        elif type(result[TYPE_NAME]) == list: # means ['ae_param', ['struct mtk_cam_uapi_ae_param ...]]
            member_name = result[MEMBER_NAME]
            type_name = result[TYPE_NAME]
            result_list.append([member_name, main_parsig(type_name)])
    return result_list


# ## main_flatten
def main_flatten(meta_stats_cfg_parse_result, last_name, out_dict):
    for index, line in enumerate(meta_stats_cfg_parse_result):
        MEMBER_NAME = 0
        CONTENT = 1
        member_name = last_name + line[MEMBER_NAME]
        contents = line[CONTENT]

        if type(contents) == str:
            if re.search("REG_R", line[CONTENT]):
                size_byte = str(int(32/8))
            else:
                size_byte = str(int(int(line[CONTENT])/8))
            address, field_list = get_address_info(member_name)
            out_dict.setdefault(member_name, ["", address, size_byte, field_list])

        elif type(contents) == list:
            out_dict = main_flatten(contents, member_name + ".", out_dict)
    return out_dict

def make_draft_json(member_dict, dir_draft_json):
    out_dict = {}
    for index, member_name in enumerate(member_dict.keys()):
        [offset, address, size, field_list] = member_dict[member_name]
        out_dict.setdefault(index, [member_name, "offset", int(address, 16), int(size)])
        if field_list:
            out_dict[index].append(field_list)
    write_json(out_dict, dir_draft_json)

def make_offset_c(member_dict, dir_offset_c):
    global path_setting
    include_headr = path_setting.include_headr
    main_struct_name = path_setting.main_struct_name
    out_offset_cfg_name = path_setting.out_offset_cfg_name

    instance_name = "in_meta"
    out_offset = ""
    for member_name in member_dict.keys():
        member_name = re.sub("\[[a-zA-Z_]+\]", "[0]", member_name)
        out_offset += '        fprintf(pCfgFile, "{1}, %p\\n",&({0}.{1}));\n'.format(instance_name, member_name)

    # prefix
    prefix = """#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "MyTypes.h"
#include \"""" + include_headr + """\"

int main(int argc, char *argv[]) {

    char* offsetFile = \"""" + out_offset_cfg_name + """\";

    struct """ + main_struct_name + """ in_meta;

    FILE* pCfgFile = fopen (offsetFile,"w");

    if (pCfgFile!=NULL)
    {\n"""

    # surffix
    surffix = """
        fclose(pCfgFile);
        printf("end of main\\n");
    }
    else if (pCfgFile==NULL)
    {
        printf("can not fopen for config file\\n");
    }
    return 0;
}"""

    with open(dir_offset_c, "w") as file:
        file.write(prefix)
        file.write(out_offset)
        file.write(surffix)
    print("[Log] | D | [make_offset_c] Finished write file: ", os.path.abspath(dir_offset_c))

def main(pass_num, platform):
    global pattern
    global path_setting
    global struct_dict
    global define_dict
    global dict_address

    pattern = PatternRule(pass_num)
    path_setting = Path(pass_num)

    dict_address = parse_address_list(path_setting.hw_address_list)

    ## get header abspath & get header's contents
    header_list = get_header_abspath_list(path_setting.include_headr_path)

    all_header_contents = []
    for header in header_list:
        all_header_contents.extend(read_file(header))

    cam_raw_header = get_cam_raw_abspath(path_setting.cam_raw_path)
    cam_raw_contents = read_file(cam_raw_header)

    define_dict = get_define_dict(all_header_contents)

    ## get_struct_dict
    struct_dict = parse_all_struct(all_header_contents)

    ## get main block
    meta_stats_cfg_block = struct_dict[path_setting.main_struct_name]

    # ## main_parsing
    meta_stats_cfg_parse_result = main_parsig(meta_stats_cfg_block)
    init_dict = OrderedDict() # should use before python 3.6
    member_dict = main_flatten(meta_stats_cfg_parse_result, "", init_dict)

    version = get_header_version(all_header_contents, pattern)

    # ## write draft_json
    dir_draft_json = os.path.join(root_path, platform, "json", (pass_num + "_draft.json." + version))
    make_draft_json(member_dict, dir_draft_json)

    # # Generate main.c
    dir_offset_c = os.path.join(root_path, platform, "json", (pass_num + "_offset.c"))
    make_offset_c(member_dict, dir_offset_c)

def is_pass_num_valid(pass_num):
    pass_num_list=["p1", "p1w", "p2", "all"]
    if pass_num not in pass_num_list:
        print("[Log] | E | [is_pass_num_valid] INVALID Argument: pass_num =", pass_num)
        return False
    return True

def is_platform_vaild(platform):
    if not platform:
        print("[Log] | E | [is_platform_vaild] INVALID Argument: platform =", platform)
        pass
    else:
        header_path = join(root_path, platform)
        if os.path.exists(header_path):
            return True
        else:
            print("[Log] | E | [is_platform_vaild] INVALID Argument: platform =", platform)
            pass
    return False

def parse_argv():
    parser = ArgumentParser()
    parser.add_argument("-p", "--pass_num", help="Pass_num: p1/p2/all", dest="pass_num")
    parser.add_argument("-pf", "--platform", help="Platform: mt6893/mt8195/mt...", dest="platform")
    args = parser.parse_args()
    return args

if __name__ == '__main__':
    global root_path

    args = parse_argv()
    tool_path = os.path.dirname(abspath(__file__))
    root_path = os.path.dirname(tool_path)

    pass_num = args.pass_num
    platform = args.platform

    if is_pass_num_valid(pass_num) and is_platform_vaild(platform):
        if (pass_num == "p1") or (pass_num == "p1w") or (pass_num == "p2"):
            main(pass_num, platform)
        elif pass_num == "all":
            main("p1", platform)
            main("p2", platform)
            main("p1w", platform)

    print("[Log] | D | [main] Script End")