import json
import os
import re
import sys
from argparse import ArgumentParser
from collections import OrderedDict # should use before python 3.6
from os.path import abspath, join

def load_json(json_file):
    try:
        with open(json_file, "r") as f:
            out_dict = json.load(f, object_pairs_hook=OrderedDict)
        print("[Log] | D | [load_json] Load json file: {}".format(json_file))
        return out_dict
    except FileNotFoundError:
        print("[Log] | E | [load_json] Fail to open file: {}".format(json_file))
        return {}

def write_json(data, filename, indent=4):
    print("[Log] | D | [write_json] Saving json file:", filename)
    with open(filename,"w") as f:
        json.dump(data, f, indent=indent)
    print("[Log] | D | [write_json] Finished writing json file.")

## parse offset.cfg
def parse_offset_cfg(offset_cfg):
    try:
        with open(offset_cfg, "r") as f:
            lines = f.readlines()

        offset_dict = OrderedDict()
        [member_name, base_address] = lines[0].split(",")
        offset_dict.setdefault(member_name, 0)

        for line in lines[1:]:
            [member_name, address] = line.split(",")
            offset_dict.setdefault(member_name, (int(address, 16)-int(base_address, 16)))
        return offset_dict

    except FileNotFoundError:
        print("[Log] | E | [parse_offset_cfg] Fail to open file: {}".format(offset_cfg))
        return {}

## Merge offset.cfg and member_dict
def merge_offset_json(draft_json, offset_dict):
    MEMBER_NAME = 0
    OFFSET = 1
    for (index, line) in draft_json.items():
        member_name = line[MEMBER_NAME]
        member_name_ = re.sub(r"\[[a-zA-Z_]+\]", "[0]", member_name)
        offset = offset_dict[member_name_]
        other = line[2:]
        draft_json[index] = [member_name, offset] + other
    return draft_json

def get_dir_draft_json(root_path, platform, pass_num):
    path = ""
    for root, _, files in os.walk(join(root_path, platform, "json")):
        for file in files:
            if (pass_num + "_draft.json") in file:
                path =  join(root, file)
    if len(path) < 1 :
        print("[Log] | E | [get_dir_draft_json] Fail to find draft json")
    return path

def get_json_version(dir_draft_json):
    return dir_draft_json.split(".")[-1].strip()

# Main
def main(pass_num, platform):
    dir_draft_json = get_dir_draft_json(root_path, platform, pass_num)
    dir_offset_cfg = join(root_path, platform, "json", (pass_num + "_offset.cfg"))

    offset_dict = parse_offset_cfg(dir_offset_cfg)

    draft_json = load_json(dir_draft_json)

    out_json = merge_offset_json(draft_json, offset_dict)
    version = get_json_version(dir_draft_json)
    dir_meta_json = join(root_path, platform, "json", "isp_reg_{}_meta_{}.json".format(pass_num, version))
    write_json(out_json, dir_meta_json)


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