"""Scale DFQ link masses and inertia tensors to the measured hand mass."""

import sys
import xml.etree.ElementTree as ET


HAND_MASS_KG = 0.58605


def scale_hand(robot, side):
    links = [link for link in robot.findall('link')
             if link.get('name').startswith(side + '_') and link.find('inertial') is not None]
    if len(links) != 13 or not any(link.get('name') == f'{side}_hand_base_link' for link in links):
        raise ValueError(f'Expected a palm and 12 finger links for the {side} hand')

    scale = HAND_MASS_KG / sum(float(link.find('inertial/mass').get('value')) for link in links)
    for link in links:
        for element in (link.find('inertial/mass'), link.find('inertial/inertia')):
            for key, value in element.items():
                element.set(key, f'{float(value) * scale:.12g}')


if __name__ == '__main__':
    source, output, sides = sys.argv[1:]
    model = ET.parse(source, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    for side in sides:
        scale_hand(model.getroot(), side)
    model.write(output, encoding='utf-8', xml_declaration=True)
