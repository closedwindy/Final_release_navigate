from setuptools import setup

package_name = 'robot_nav_postproc'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    py_modules=['orientation_postprocessor'],  # ¡û ¹Ø¼ü£¡Ìí¼ÓÕâÐÐ
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hhw',
    maintainer_email='hhw@example.com',
    description='Orientation post-processor for Nav2',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'orientation_postprocessor = orientation_postprocessor:main',  # ¡û ×¢ÒâÕâÀïÒ²¸ÄÁË£¡
        ],
    },
)