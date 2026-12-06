#!/usr/bin/env python3
"""Executa o xacro e imprime o URDF em uma unica linha, sem comentarios.

O gazebo_ros2_control passa o robot_description como um argumento
`--param robot_description:=<xml>` para o parser de argumentos do ROS.
URDFs com quebras de linha/comentarios (e caminhos com acentos nos
comentarios gerados pelo xacro) quebram esse parser. A versao minificada
evita o problema.
"""

import subprocess
import sys
import xml.etree.ElementTree as ET


def main():
    result = subprocess.run(
        ['xacro'] + sys.argv[1:],
        check=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True)
    root = ET.fromstring(result.stdout)
    print(ET.tostring(root, encoding='unicode'))


if __name__ == '__main__':
    main()
