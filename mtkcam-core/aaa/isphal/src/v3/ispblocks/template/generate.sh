#!/bin/bash

if [ "$1" == "" ]; then
    echo "argument 1 must be exists"
    exit 1
fi

ARGUMENT="$1"
UPPER_NAME=${ARGUMENT^^}
LOWER_NAME=${ARGUMENT,,}
HEADER=HwBlock${UPPER_NAME}.h
SOURCE=HwBlock${UPPER_NAME}.cpp

cat HwBlock____h | sed -e "s/\${uppercase}/${UPPER_NAME}/g" | sed -e "s/\${lowercase}/${LOWER_NAME}/g" > $HEADER
cat HwBlock____cpp | sed -e "s/\${uppercase}/${UPPER_NAME}/g" | sed -e "s/\${lowercase}/${LOWER_NAME}/g" > $SOURCE

echo "generated header/source = ${HEADER} / ${SOURCE}"

