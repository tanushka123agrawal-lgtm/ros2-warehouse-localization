from setuptools import setup
setup(name='warehouse_localization',version='0.1.0',
      packages=['warehouse_localization'],install_requires=['setuptools'],
      data_files=[('share/ament_index/resource_index/packages',['resource/warehouse_localization']),
                  ('share/warehouse_localization',['package.xml']),
                  ('share/warehouse_localization/launch',['launch/warehouse.launch.py'])],
      maintainer='Warehouse Localization project',maintainer_email='maintainer@example.invalid',
      description='A simulated warehouse robot localization lab',license='MIT',
      entry_points={'console_scripts':[
        'simulator=warehouse_localization.ros_nodes:sim_main',
        'localizer=warehouse_localization.ros_nodes:fusion_main']})
