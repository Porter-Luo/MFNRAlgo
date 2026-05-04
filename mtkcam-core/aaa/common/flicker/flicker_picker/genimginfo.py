#!/usr/bin/env python3

import os
import re
from argparse import ArgumentParser

log_tag = 'genimginfo'
sensor_modes_v1 = {'.pre': 'Preview',
                   '.cap': 'Capture',
                   '.normal_video': 'Video',
                   '.hs_video': 'Video1',
                   '.slim_video': 'Video2',
                   '.custom1': 'Custom1',
                   '.custom2': 'Custom2',
                   '.custom3': 'Custom3',
                   '.custom4': 'Custom4',
                   '.custom5': 'Custom5'}
sensor_modes_v2 = {'frame_desc_prev': 'Preview',
                   'frame_desc_cap': 'Capture',
                   'frame_desc_vid': 'Video',
                   'frame_desc_hs_vid': 'Video1',
                   'frame_desc_slim_vid': 'Video2',
                   'frame_desc_cus1': 'Custom1',
                   'frame_desc_cus2': 'Custom2',
                   'frame_desc_cus3': 'Custom3',
                   'frame_desc_cus4': 'Custom4',
                   'frame_desc_cus5': 'Custom5'}

sensor_modes_sort = ['Preview', 'Capture', 'Video', 'Video1', 'Video2',
                     'Custom1', 'Custom2', 'Custom3', 'Custom4', 'Custom5']
bin_ratio = '1,2'
error_log_file = 'log.txt'


def my_print(*my_args):
    print('[%s] %s' % (log_tag, my_args[0]))


def parsing_sensor_id(sensor_name, sensor_id_path):
    sensor_id = ''
    sensor_name_first = sensor_name.split('_')[0]
    sensor_name_id = sensor_name_first.upper() + '_SENSOR_ID'
    with open(sensor_id_path, 'rt') as f:
        for line in f:
            line_strip = line.strip()
            if line_strip.startswith('#define'):
                line_split = line.strip().split()
                if line_split[1] == sensor_name_id:
                    sensor_id = line_split[2]
    return sensor_id


def parsing_binning_list(custom_file_path):
    custom_id = ''
    comment_depth = 0

    binning_list = []

    sensor_mode = ''
    with open(custom_file_path, 'rt') as f:
        for line in f:
            line_strip = line.strip()
            if line_strip.startswith('/*') and line_strip.endswith('*/'):
                continue
            elif line_strip.startswith('//'):
                continue
            elif line_strip == '':
                continue
            elif line_strip.startswith('/*'):
                comment_depth = comment_depth + 1
                continue
            elif line_strip.endswith('*/'):
                comment_depth = comment_depth - 1
                continue
            if comment_depth == 0:
                if line_strip.startswith('case'):
                    colon_position = line_strip.find(':')
                    custom_id = line_strip[:colon_position].split()[1]
                elif custom_id != '':
                    double_equal_position = line_strip.find('==')
                    if double_equal_position != -1:
                        sensor_mode = line_strip[double_equal_position:][:-1].split()[1].strip()
                    elif line_strip.startswith('return') and sensor_mode != '':
                        colon_position = line_strip.find(':')
                        binning_ratio = line_strip[:colon_position].split()[1]
                        binning_list.append([custom_id, sensor_mode, binning_ratio])
                        sensor_mode = ''
                # elif line_strip.startswith('default'):
                #        custom_id = ''
    return binning_list


def find_enum_list(enum_file_path):
    enum_list = []
    enum_value = 0
    start_parsing = 0
    with open(enum_file_path, 'rt') as f:
        for line in f:
            line_strip = line.strip()
            if line_strip.startswith('typedef enum {'):
                start_parsing = 1
            elif line_strip.startswith('}'):
                start_parsing = 0
            if start_parsing == 0:
                continue
            else:
                if line_strip.startswith('SENSOR_SCENARIO_ID'):
                    scenario_name = line_strip[:-1].split(',')[0].split()[0]
                    if scenario_name == 'SENSOR_SCENARIO_ID_MIN':
                        # enum_value = int(line_strip[:-1].split(',')[0].split()[2])
                        enum_value = 0
                    else:
                        enum_list.append([scenario_name, enum_value])
                        enum_value = enum_value + 1

    return enum_list


def parsing_scenario_enum(binning_list):
    enum_list = find_enum_list(enum_file_path)
    tmp_list = binning_list
    for i in binning_list:
        find = 0
        for j in enum_list:
            if i[1] == j[0]:
                index = j[1]
                tmp_list[binning_list.index(i)].append(str(index))
                find = 1
                break
        if find == 0:
            tmp_list[binning_list.index(i)].append('-1')
    return binning_list


if __name__ == '__main__':
    is_v1 = False
    is_v2 = False
    end_char = ''

    # define argument parser
    parser = ArgumentParser()
    parser.add_argument('-s', dest='sensor', help='image sensor name')
    parser.add_argument('-i', dest='import_path', help='import source path')
    parser.add_argument('-e', dest='export_path', help='export config path')
    parser.add_argument('-p', dest='flicker_out_path', help='flicker picker path')
    parser.add_argument('-x', dest='custom_file_path', help='custom binning file path')
    parser.add_argument('-y', dest='sensor_id_file_path', help='sensor ID definition file path')
    parser.add_argument('-z', dest='enum_file_path', help='sensor mode enum definition file path')

    # parse and verify arguments
    args = parser.parse_args()
    my_print('Start (%s)' % args.sensor)
    my_print('args.sensor = %s' % args.sensor)
    my_print('args.import_path = %s' % args.import_path)
    my_print('args.export_path = %s' % args.export_path)
    my_print('args.flicker_out_path = %s' % args.flicker_out_path)
    my_print('args.custom_file_path = %s' % args.custom_file_path)
    my_print('args.sensor_id_file_path = %s' % args.sensor_id_file_path)
    my_print('args.enum_file_path = %s' % args.enum_file_path)
    if args.sensor is None or args.import_path is None or args.export_path is None or args.flicker_out_path is None:
        parser.print_help()
        # sys.exit(-1)
    if not os.path.isdir(args.export_path):
        os.makedirs(args.export_path)

    sensors = args.sensor.split()
    my_print('Sensors: %s' % sensors)
    import_paths = args.import_path.split()
    flicker_out_path = args.flicker_out_path
    custom_file_path = args.custom_file_path
    sensor_id_file_path = args.sensor_id_file_path
    enum_file_path = args.enum_file_path

    # get export config file
    export_config_files = {}
    for sensor in sensors:
        export_config_files[sensor] = os.path.join(args.export_path, '%s.conf' % sensor)
    my_print('Export path: %s' % export_config_files)

    # Search source file
    my_print('----- Search source file -----')
    folders = {}
    for sensor in sensors:
        my_print('Sensor name: %s' % sensor)
        find_driver_folder = False
        for import_path in import_paths:
            folder = os.path.join(import_path, sensor)
            my_print('  Check folder: %s' % folder)
            if os.path.isdir(folder):
                folders[sensor] = folder
                find_driver_folder = True
                my_print('    Find %s folder.' % sensor)
                break
        if find_driver_folder is False:
            my_print('    WARNING: No sensor driver folder. (%s)' % sensor)
            with open(os.path.join(flicker_out_path, error_log_file), 'at') as file_out:
                file_out.write('No sensor driver folder. (%s)\n' % sensor)
    my_print('Sensor driver folders: %s' % folders)

    source_files = {}
    already_find_source = False
    for index, folder in zip(folders.keys(), folders.values()):
        my_print('In folder: %s' % folder)
        for source in os.listdir(folder):
            my_print('  Check file: %s' % source)
            if re.findall('^.*.c$', source):
                my_print('    Check source code: %s' % source)
                with open(os.path.join(folder, source), 'rt') as f:
                    for line in f:
                        if re.findall('sensor_id.*SENSOR_ID', line):
                            my_print('    Sensor driver found. (%s)' % index)
                            source_files[index] = os.path.join(folder, source)
                            already_find_source = True
                            break
            if already_find_source:
                break
        if already_find_source is False:
            my_print('    WARNING: No sensor driver found in folder. (%s)' % folder)
            with open(os.path.join(flicker_out_path, error_log_file), 'at') as file_out:
                file_out.write('No sensor driver found in folder. (%s)\n' % folder)
        else:
            already_find_source = False
    my_print('source files = %s' % source_files)

    # parsing source file
    my_print('----- Parsing source file -----')
    for index, source_file in zip(source_files.keys(), source_files.values()):
        need_parse = False
        sensor_conf = {}
        sensor_mode = None
        pclk = None
        linelength = None
        grabheight = None
        find_parse_section = False
        defineDict = {'0': '0', '1': '1'}
        lineStrip = None
        linelength = None
        defineName = None
        ifDepth = 0
        ifDepthUsableDict = {0: True}
        defaultParsingFinished = False

        my_print('index = %s' % index)
        my_print('source file = %s' % source_file)

        # get sensor id
        sensor_id = parsing_sensor_id(index, sensor_id_file_path)
        my_print('sensor id = %s' % sensor_id)

        # get binning info
        binning_list = parsing_binning_list(custom_file_path)
        my_print('binning_list = %s' % binning_list)

        # add sensor mode enum field in binning list
        binning_list = parsing_scenario_enum(binning_list)

        with open(source_file, 'rt') as f:
            for line in f:
                lineStrip = line.strip()

                # search #define
                if lineStrip.startswith('#define') and ifDepthUsableDict[ifDepth] == True:
                    name = lineStrip.split()[1]
                    length = len(lineStrip.split())
                    if length >= 3:
                        value = lineStrip.split()[2]
                    else:
                        value = ''
                    defineDict[name] = value
                    # my_print('add defineDict[%s] = (%s)' % (name, defineDict[name]))

                # search #if/#ifdef
                if lineStrip.startswith('#if' or '#ifdef'):
                    # my_print('[##] lineStrip is (%s)' % lineStrip)
                    ifDepth = ifDepth + 1
                    # my_print('  [##] ifDepth = %s' % ifDepth)
                    defineName = lineStrip.split(' ')[1]
                    # my_print('  [##] searching for defineName(%s) in defineDict...' % defineName)
                    if defineName in defineDict.keys():
                        # my_print('    [##] defineDict[%s] = (%s)' % (defineName, defineDict[defineName]))
                        if defineDict[defineName] != '0' and ifDepthUsableDict[ifDepth - 1] == True:
                            ifDepthUsableDict[ifDepth] = True
                        else:
                            ifDepthUsableDict[ifDepth] = False
                    else:
                        # my_print('    [##] defineName(%s) is not in the define list' % defineName)
                        ifDepthUsableDict[ifDepth] = False

                    # my_print('  [##] ifDepthUsableDict = %s' % ifDepthUsableDict)

                if lineStrip.startswith('#else') and ifDepthUsableDict[ifDepth - 1] == True:
                    ifDepthUsableDict[ifDepth] = not ifDepthUsableDict[ifDepth]
                if lineStrip.startswith('#end'):
                    ifDepth = ifDepth - 1

                if not ifDepthUsableDict[ifDepth]:
                    continue

                if re.findall('static struct imgsensor_info_struct', line) or re.findall('static imgsensor_info_struct',
                                                                                         line):
                    need_parse = True
                    find_parse_section = True
                    is_v1 = True
                    end_char = '{'
                    sensor_modes = sensor_modes_v1
                    defaultLastMode = '.custom5'
                elif re.findall('static struct subdrv_mode_struct mode_struct\[] = {', line):
                    need_parse = True
                    find_parse_section = True
                    is_v2 = True
                    end_char = ','
                    sensor_modes = sensor_modes_v2
                    defaultLastMode = 'frame_desc_cus5'
                elif re.findall('};', line) and need_parse is True:
                    need_parse = False
                    break

                if need_parse:
                    # identify sensor mode
                    if is_v1:
                        sensor_mode_section_start = re.findall('\\..+=.+{', lineStrip)
                    else:
                        sensor_mode_section_start = re.findall('\\.frame_desc.+=.+frame_desc_.+,', lineStrip)

                    if sensor_mode_section_start and sensor_mode_section_start[0].startswith('.') and \
                            sensor_mode_section_start[0].endswith(end_char):
                        # my_print('sensor mode start = %s' % sensor_mode_section_start)
                        if is_v1:
                            mode = lineStrip.split('=')[0].strip()
                        else:
                            mode = lineStrip.split('=')[1].strip()[:-1]
                        if defaultParsingFinished:
                            if is_v1:
                                sensor_mode = mode.split('.')[1].capitalize()
                            else:
                                sensor_mode = (mode.split('_')[2][:3]+'tom'+mode.split('_')[2][3:]).capitalize()
                            sensor_modes_sort.append(sensor_mode)
                        if mode in sensor_modes.keys():
                            sensor_mode = sensor_modes[mode]
                            if mode == defaultLastMode:
                                defaultParsingFinished = True

                    if is_v1:
                        height_str = '\\.grabwindow_height'
                    else:
                        height_str = '\\.h2_tg_size'

                    if sensor_mode and re.findall('\\.pclk', line):
                        if lineStrip.startswith('.'):
                            pclk = lineStrip.split('=')[1].split(',')[0].strip()
                    elif sensor_mode and re.findall('\\.linelength', line):
                        if lineStrip.startswith('.'):
                            linelength = lineStrip.split('=')[1].split(',')[0].strip()
                    elif sensor_mode and re.findall(height_str, line):
                        if lineStrip.startswith('.'):
                            grabheight = lineStrip.split('=')[1].split(',')[0].strip()

                    if sensor_mode and pclk and linelength and grabheight:
                        sensor_conf[sensor_mode] = (pclk, linelength, grabheight)
                        sensor_mode = None
                        pclk = None
                        linelength = None
                        grabheight = None

        my_print('find_parse_section = %s' % find_parse_section)
        if find_parse_section is False or not sensor_conf:
            my_print('    WARNING: No parsing section found in file. (%s)' % source_file)
            with open(os.path.join(flicker_out_path, error_log_file), 'at') as file_out:
                file_out.write('No parsing section found in file. (%s)\n' % source_file)
        else:
            # my_print('Dump to config: %s' % index)
            my_print('Sensor conf = %s' % sensor_conf)

            with open(export_config_files[index], 'wt') as file_out:
                file_out.write('[Sensor]\n')
                file_out.write('name = %s\n' % re.sub('_', '', index))
                file_out.write('bin_ratio = %s\n' % bin_ratio)
                file_out.write('\n')
                # my_print('[Sensor]')
                # my_print('name = (%s)' % re.sub('_', '', index))
                # my_print('bin_ratio = (%s)' % bin_ratio)

                # my_print('mode = %s' % sensor_modes_sort)
                # my_print('sensor_conf.keys = %s' % sensor_conf.keys())
                mode_index = -1
                for mode in sensor_modes_sort:
                    mode_index = mode_index + 1
                    if mode not in sensor_conf.keys():
                        # my_print('WARNING: no sensor info for [%s] mode' % mode)
                        continue

                    pclk, linelength, grabheight = sensor_conf[mode]
                    file_out.write('[%s]\n' % mode)
                    file_out.write('read_freq = %s\n' % pclk)
                    for i in binning_list:
                        if int(sensor_id, 0) == int(i[0], 0) and mode_index == int(i[3]):
                            linelength = int(linelength) * int(i[2])
                            my_print(
                                'sensor binning. sensor name(%s) sensor id(%s) scenario name(%s) binning ratio(%s)' % (
                                index, sensor_id, i[1], i[2]))
                            break
                    file_out.write('pixel_line = %d\n' % int(linelength))
                    file_out.write('column_length = %d\n' % (int(grabheight) - 25))
                    file_out.write('\n')
                    # my_print('[%s]' % mode)
                    # my_print('read_freq = (%s)' % pclk)
                    # my_print('pixel_line = (%s)' % linelength)
                    # my_print('column_length = (%s)' % (int(grabheight) - 25))
    my_print('End (%s)' % args.sensor)
