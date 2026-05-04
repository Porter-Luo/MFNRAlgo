#!/bin/bash
curdir=$(dirname $0)

if [ -z "$1" ]
    then
        echo "no platform information"
        exit 1
fi

if [ ! -d $curdir/../$1 ]
    then
        echo "no platform folder"
        exit 1
fi

if [ ! -d $curdir/../$1/json ]
    then
        mkdir $curdir/../$1/json
fi

# generate offset file
python $curdir/metabuffer_parser.py -p all -pf $1 &> /dev/null

if [ ! -f $curdir/../$1/json/p1_offset.c ]
    then
        echo "metabuffer_parser.py p1 parse fail"
        exit 1
else
        echo "metabuffer_parser.py p1 parse done"
fi

if [ ! -f $curdir/../$1/json/p2_offset.c ]
    then
        echo "metabuffer_parser.py p2 parse fail"
        exit 1
else
        echo "metabuffer_parser.py p2 parse done"
fi

# build offset file to execute file
g++ -std=c++11 -w $curdir/../$1/json/p1_offset.c -I $curdir/../$1 -o $curdir/../$1/json/p1_offset
g++ -std=c++11 -w $curdir/../$1/json/p2_offset.c -I $curdir/../$1 -o $curdir/../$1/json/p2_offset

# excute offset file
$curdir/../$1/json/p1_offset &> /dev/null
$curdir/../$1/json/p2_offset &> /dev/null
mv p1_offset.cfg $curdir/../$1/json/
mv p2_offset.cfg $curdir/../$1/json/

# combine json & offset
python $curdir/merge_offset.py -p all -pf $1 &> /dev/null

# remove file
rm $curdir/../$1/json/p1_offset
rm $curdir/../$1/json/p2_offset
rm $curdir/../$1/json/p1_offset.c
rm $curdir/../$1/json/p2_offset.c
rm $curdir/../$1/json/p1_offset.cfg
rm $curdir/../$1/json/p2_offset.cfg
rm $curdir/../$1/json/p1_draft.json.*
rm $curdir/../$1/json/p2_draft.json.*

# [optional] support p1w after ISP7S
if [ ! -f $curdir/../$1/json/p1w_offset.c ]
    then
        echo "[optional] metabuffer_parser.py p1w parse fail"
        exit 1
else
        echo "metabuffer_parser.py p1w parse done"
        # build offset file to execute file
        g++ -std=c++11 -w $curdir/../$1/json/p1w_offset.c -I $curdir/../$1 -o $curdir/../$1/json/p1w_offset

        # excute offset file
        $curdir/../$1/json/p1w_offset &> /dev/null
        mv p1w_offset.cfg $curdir/../$1/json/

        # combine json & offset
        python $curdir/merge_offset.py -p p1w -pf $1 &> /dev/null

        # remove file
        rm $curdir/../$1/json/p1w_offset
        rm $curdir/../$1/json/p1w_offset.c
        rm $curdir/../$1/json/p1w_offset.cfg
        rm $curdir/../$1/json/p1w_draft.json.*
fi