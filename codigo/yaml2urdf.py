import yaml
from xml.etree.ElementTree import Element, SubElement, tostring, ElementTree
from xml.dom.minidom import parseString

def dict_to_urdf(yaml_dict):
    robot = Element('robot', name=yaml_dict['robot']['name'])
    
    for link in yaml_dict['robot']['links']:
        link_element = SubElement(robot, 'link', name=link['name'])
        visual = SubElement(link_element, 'visual')
        origin = SubElement(visual, 'origin', 
                            xyz=' '.join(map(str, link['visual']['origin']['xyz'])), 
                            rpy=' '.join(map(str, link['visual']['origin']['rpy'])))
        geometry = SubElement(visual, 'geometry')
        geom_type = list(link['visual']['geometry'].keys())[0]
        geom_element = SubElement(geometry, geom_type)
        for key, value in link['visual']['geometry'][geom_type].items():
            geom_element.set(key, ' '.join(map(str, value)) if isinstance(value, list) else str(value))
        material = SubElement(visual, 'material', name=link['visual']['material']['name'])
        color = SubElement(material, 'color', 
                           rgba=' '.join(map(str, link['visual']['material']['color']['rgba'])))

    for joint in yaml_dict['robot']['joints']:
        joint_element = SubElement(robot, 'joint', name=joint['name'], type=joint['type'])
        parent = SubElement(joint_element, 'parent', link=joint['parent'])
        child = SubElement(joint_element, 'child', link=joint['child'])
        origin = SubElement(joint_element, 'origin', 
                            xyz=' '.join(map(str, joint['origin']['xyz'])), 
                            rpy=' '.join(map(str, joint['origin']['rpy'])))
        
        if 'axis' in joint:
            axis = SubElement(joint_element, 'axis', xyz=' '.join(map(str, joint['axis']['xyz'])))
        
        if 'limit' in joint:
            limit = SubElement(joint_element, 'limit')
            for key, value in joint['limit'].items():
                limit.set(key, str(value))

    return tostring(robot, 'utf-8').decode('utf-8')

def format_xml(xml_str):
    dom = parseString(xml_str)
    return dom.toprettyxml(indent="  ")

def yaml_to_urdf(yaml_path, urdf_path):
    with open(yaml_path, 'r') as file:
        yaml_dict = yaml.safe_load(file)
    
    urdf_str = dict_to_urdf(yaml_dict)
    formatted_urdf_str = format_xml(urdf_str)
    
    with open(urdf_path, 'w') as file:
        file.write(formatted_urdf_str)

if __name__ == '__main__':
    yaml_path = 'robot.yaml'
    urdf_path = 'robot.urdf'
    yaml_to_urdf(yaml_path, urdf_path)
