import re
from pathlib import Path
from setuptools import setup


package_name = 'armchaos'

# PyPI shows the README; relative links are made absolute so they work there
_url = 'https://github.com/darshmenon/armchaos'
_readme = (Path(__file__).parent / 'README.md').read_text(encoding='utf-8')
_readme = re.sub(r'(!\[[^\]]*\]\()(?!https?:|#)', rf'\1{_url}/raw/main/', _readme)
_readme = re.sub(r'((?<!!)\[[^\]]*\]\()(?!https?:|#|mailto:)', rf'\1{_url}/blob/main/', _readme)

setup(
    name=package_name,
    version='0.3.2',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    python_requires='>=3.9',
    install_requires=['setuptools', 'pyyaml'],
    zip_safe=True,
    maintainer='darshmenon',
    maintainer_email='darshmenon02@gmail.com',
    description='Break a ros2_control arm on purpose (frozen, late, noisy, NaN or spoofed joint states, a deactivated controller) and restore it.',
    long_description=_readme,
    long_description_content_type='text/markdown',
    url='https://github.com/darshmenon/armchaos',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['armchaos = armchaos.cli:main']},
)
