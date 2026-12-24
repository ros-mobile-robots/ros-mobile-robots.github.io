# Component Model Checks

A wrong model can look right. The wheel sits a few millimetres too low. A triangle is missing on the far side. A file is in the repository but not in the installed package. On every pull request, the checks of [`robot_component_models`]({{ component_models_src_url }}/README.md) look for such mistakes.

The checks are scripts and tests in the package, next to the generators. For a new part, there are two kinds:

- **Shared checks:** these exist already. They cover your part once you have registered it and written its files. The mesh checker reads every file in the manifest and finds a damaged mesh. The registration tests find a missing picture or a missing page. Both are among [the commands that you run on your PC](generators.md#write-the-files-and-check-them). The ROS builds find a file that isn't installed. They run on your pull request.
- **A check that you write:** the shared checks don't know what your part really looks like. When you [add a part](generators.md#add-a-part), you write a check of a property that a reader can see, and compare it with its source. For a laser scanner, this can be the diameter of the base or the number of mounting holes from the data sheet.

This page says what each check catches, how it works and what to do when it fails. [Component Models](index.md) shows how to use the parts. The checks compare files and shapes with numbers. They can't tell you whether a part fits a real robot.

## Which check failed?

The names in the first column are the ones on your pull request. Open the failed check there and look for the step that failed. Its message usually names the file or the test.

| Check | The mistake it catches | What to do first |
|:--|:--|:--|
| [Regenerate meshes](#regenerate-meshes-do-the-files-come-from-the-generator) | The files in `meshes/` aren't the ones that the generators write. | Look which files differ. If you expected the change, write all files again [in the container]({{ component_models_src_url }}/CONTRIBUTING.md#the-generator-environment-in-a-container) and commit them with the [manifest]({{ component_models_src_url }}/meshes/manifest.yaml). If not, find the cause in the generator first. |
| [Mesh checks](#mesh-checks-is-every-file-a-sound-mesh) | A mesh is damaged, or a part has [the wrong size](#unit-tests-does-the-caster-have-the-right-size). | Run the failed script or test on your PC and follow the file or the comparison that it names. Change a reading in a test only if its source says so. |
| [glTF validator](#gltf-validator) | A `.glb` file breaks the rules of its format. | Write the named file again. If the validator reports the same error or warning for the new file, look at the code that writes it. |
| [ROS noetic, catkin](#ros-builds-is-everything-installed)<br>ROS noetic, colcon<br>ROS humble, colcon | The package doesn't build, or a file is missing from the installed package. | If the build failed, read its message. Otherwise compare the names in the log with the install rules in [`CMakeLists.txt`]({{ component_models_src_url }}/CMakeLists.txt). |
| [Code style](#code-style) | The Python code breaks a style rule, or a function has no types. | Run [flake8 and mypy]({{ component_models_src_url }}/CONTRIBUTING.md#the-code-style-check) on your PC. |

[Run CI's checks locally]({{ component_models_src_url }}/CONTRIBUTING.md#run-cis-checks-locally) has the commands for most of them. The [workflow file]({{ component_models_src_url }}/.github/workflows/ci.yml) defines them all.

## Regenerate meshes: do the files come from the generator?

It is easy to change a [generator](generators.md) and to forget to write its files again. It is just as easy to repair a file by hand. In both cases, the next run of the generator changes something that nobody expects.

This check therefore builds all parts from scratch and compares every file with the one in the repository, byte by byte. It does so twice, because a generator that writes something else each time is a mistake too. The [steps of the check]({{ component_models_src_url }}/.github/workflows/ci.yml#L31-L34) named "first run" and "second run" start the same command:

```yaml title="ci.yml" linenums="31"
--8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:31:34"
```

Only the files are compared, so a correct change can fail as well. Another operating system can cut a surface into slightly different triangles. For this reason, the check runs in [one fixed environment]({{ component_models_src_url }}/README.md#regenerating-the-meshes), and so should your last run before a pull request.

After a failure, the workflow keeps the files that it has written under the name `regenerated-meshes`. Download them to see the difference.

??? example "All steps of the check"

    The [whole check]({{ component_models_src_url }}/.github/workflows/ci.yml#L21-L46) starts with the fixed environment, a container image with its checksum. After the two runs, three steps check the [files in millimetres](#files-in-millimetres). The last step runs only after a failure and keeps the files.

    ```yaml title="ci.yml" linenums="21"
    --8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:21:46"
    ```

??? example "How the files are compared"

    The [generation step]({{ component_models_src_url }}/generators/__main__.py#L152-L157) builds all parts, prepares the manifest text and collects the paths of both meshes and companion files.

    ```python title="__main__.py" linenums="152"
    --8<-- "{{ component_models_src_raw }}/generators/__main__.py:152:157"
    ```

    The [two paths passed to `sha256()`]({{ component_models_src_url }}/generators/__main__.py#L158-L170) refer to the fresh output and the checkout. The last comparison uses the text prepared above.

    ```python title="__main__.py" linenums="158"
    --8<-- "{{ component_models_src_raw }}/generators/__main__.py:158:170"
    ```

    [`check()`]({{ component_models_src_url }}/generators/__main__.py#L186-L189) prints every difference. A single one is enough for the exit code 1, which makes the step fail.

    ```python title="__main__.py" linenums="186"
    --8<-- "{{ component_models_src_raw }}/generators/__main__.py:186:189"
    ```

### The check leaves your files alone

A check that repairs what it finds would hide the mistake. A [unit test]({{ component_models_src_url }}/tests/test_generators_command.py#L244-L250) makes sure that this one doesn't. It changes a file on purpose, the license file beside a mesh, and runs the check. The check must report this file. Afterwards, all files must be exactly as they were before the check.

```python title="test_generators_command.py" linenums="244"
--8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:244:250"
```

??? example "The changed file and the copy of the repository"

    [`setUpClass()`]({{ component_models_src_url }}/tests/test_generators_command.py#L100-L112) copies the generators into a temporary directory, limits the part list to the camera and generates the reference files once for the class.

    ```python title="test_generators_command.py" linenums="100"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:100:112"
    ```

    [`setUp()`]({{ component_models_src_url }}/tests/test_generators_command.py#L119-L131) makes a fresh copy for each test. The snapshot and directory times are recorded after the marker is in place.

    ```python title="test_generators_command.py" linenums="119"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:119:131"
    ```

??? example "How the test notices a changed file"

    [`assert_reference_unchanged()`]({{ component_models_src_url }}/tests/test_generators_command.py#L137-L144) compares the files and the times of the folders with a record from before the check.

    ```python title="test_generators_command.py" linenums="137"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:137:144"
    ```

    Compare the paths recorded by [`snapshot()` and `folder_times()`]({{ component_models_src_url }}/tests/test_generators_command.py#L59-L92). The snapshot maps relative paths to file checksums, directory markers or symbolic link targets. The times cover the root directory and its subdirectories. Creating and deleting a temporary file can change a directory's time even when the final snapshot matches.

    ```python title="test_generators_command.py" linenums="59"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:59:92"
    ```

### Files in millimetres

Gazebo Classic can treat two corners as one if they are less than 0.001 apart in x, in y and in z, counted in the unit of the file. In a file in metres, that is a whole millimetre. Small holes then look deformed in a close-up. The [picture from the package]({{ component_models_src_url }}/README.md#millimetre-collada-files-for-close-ups-in-gazebo-classic) shows a hole in the camera board, first from the file in metres, then from a file in millimetres.

![The same mounting hole twice: ragged from the file in metres, round from the file in millimetres]({{ component_models_src_raw }}/docs/images/millimetre_collada_camera_hole.png){ width="900" height="518" loading="lazy" }

The generators can write a second set of files in millimetres for this purpose. The [check]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L111-L173) compares both sets. Each number for a position must be 1000 times the original, apart from rounding in the seventh digit. Apart from the unit, everything else in the file must be the same.

??? example "How the two sets are compared"

    The [runner]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L194-L210) first reports files that are missing or that have no counterpart in `meshes/`. Then it reads each file together with the one that has the same path in `meshes/` and applies three checks to the pair: the unit, the positions and the rest. One problem makes the check fail.

    ```python title="check_millimetre_collada.py" linenums="194"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:194:210"
    ```

    The [unit definitions]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L44-L51) set the scale factor and the tolerance for rounding to seven significant digits.

    ```python title="check_millimetre_collada.py" linenums="44"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:44:51"
    ```

    Follow the [directory and file checks]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L111-L144) from the expected set of paths to the unit declarations and the list of position array identifiers.

    ```python title="check_millimetre_collada.py" linenums="111"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:111:144"
    ```

    In [`check_positions()`]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L145-L162), follow the scaled values through the length check, the finite check and the relative tolerance.

    ```python title="check_millimetre_collada.py" linenums="145"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:145:162"
    ```

??? example "How everything else is compared"

    The [last comparison]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L165-L173) applies the same helper to both files and compares the resulting bytes.

    ```python title="check_millimetre_collada.py" linenums="165"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:165:173"
    ```

    The [helper]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L98-L105) clears the attributes and text in a copy of each document.

    ```python title="check_millimetre_collada.py" linenums="98"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:98:105"
    ```

The option for these files writes only into a new folder, so that it never replaces a file. [`check_millimetre_option.py`]({{ component_models_src_url }}/scripts/check_millimetre_option.py) tries the folders that it has to refuse, such as one inside `meshes/`, a folder that exists already, or a link to one. Each attempt runs on a copy of the generators and the meshes, with a work folder beside them. For a refused folder, the command must exit with code 2 and leave the copied meshes and the work folder unchanged.

??? example "The cases and the copy for each case"

    All cases use the [part with the fewest triangles]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L42-L48), the camera. A refusal must return exit code 2. A successful command must return 0 and print the line in `WRITTEN_ONE_FILE`.

    ```python title="check_millimetre_option.py" linenums="42"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:42:48"
    ```

    The list [`REFUSED`]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L204-L217) names the folders that the command has to refuse. Each name is a function that prepares its folder. The last lines name what the command may create in a new folder.

    ```python title="check_millimetre_option.py" linenums="204"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:204:217"
    ```

    [`main()`]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L279-L296) makes a case of every folder in the list and adds three cases with a new folder. In the last one, the command names the part twice. One failed case makes the check fail.

    ```python title="check_millimetre_option.py" linenums="279"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:279:296"
    ```

    Each case gets a [fresh copy]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L269-L276) of the generators and the meshes, beside an empty work folder.

    ```python title="check_millimetre_option.py" linenums="269"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:269:276"
    ```

??? example "What the command has to do in a case"

    [`run_option()`]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L69-L78) runs the command in the copy, with the folder of the case.

    ```python title="check_millimetre_option.py" linenums="69"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:69:78"
    ```

    [`check_refusal()`]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L223-L236) compares the exit code with 2. It also compares snapshots of `meshes/` and the work folder from before and after the command.

    ```python title="check_millimetre_option.py" linenums="223"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:223:236"
    ```

    For a new folder, [`check_new_folder()`]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L239-L263) expects exactly one new file, also when the command names the part twice.

    ```python title="check_millimetre_option.py" linenums="239"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:239:263"
    ```

## Mesh checks: is every file a sound mesh?

This check reads the finished files again. It uses other libraries than the generators, so it can find mistakes that happened while a file was written. All three files of a mesh can still agree on a wheel that misses its axle. The [unit tests](#unit-tests-does-the-caster-have-the-right-size) check that. These are the four most important kinds of damage that it finds.

**A file is missing, left over or changed.** The [manifest]({{ component_models_src_url }}/meshes/manifest.yaml) has the size and the checksum of every mesh file, and the names of the license files beside them. The folder `meshes/` must hold these files, the manifest and nothing else.

**A triangle is missing.** The surface then has a hole. In a closed surface, every edge has a triangle on both sides. The check goes through all edges of the STL file and looks for one without a partner.

**A triangle is flipped.** A triangle has a front and a back. The order of its corners decides which is which: seen from the front, they run counterclockwise.

--8<-- "includes/component-models-winding.html"

Some viewers draw only the front. A flipped triangle then looks like a hole, although all its numbers are right. So the check compares the three files of a mesh with each other. All three must have the same triangles with the same order of corners, their **winding**. It doesn't matter which corner comes first or in which order a file lists its triangles.

**The size is wrong.** A file in millimetres instead of metres makes a part a thousand times too large. The longest side of every STL file must be between 5 mm and 0.5 m. The outer dimensions must also match the manifest to about a thousandth of a millimetre.

The examples follow the script in the order in which it runs.

??? example "How the script goes through the files"

    The [steps of the check]({{ component_models_src_url }}/.github/workflows/ci.yml#L58-L64) install the Python packages of the generators and start the script. The last step runs the [unit tests](#unit-tests-does-the-caster-have-the-right-size). The check has a container of its own, from the same image as [Regenerate meshes](#regenerate-meshes-do-the-files-come-from-the-generator).

    ```yaml title="ci.yml" linenums="58"
    --8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:58:64"
    ```

    The [runner]({{ component_models_src_url }}/scripts/check_meshes.py#L627-L635) reads the manifest, loads the schema and checks the folder before visiting each file. Any problem makes the job fail.

    ```python title="check_meshes.py" linenums="627"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:627:635"
    ```

    The [schema loader]({{ component_models_src_url }}/scripts/check_meshes.py#L546-L557) checks the stored bytes even when the schema is already on disk.

    ```python title="check_meshes.py" linenums="546"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:546:557"
    ```

    The [directory comparison]({{ component_models_src_url }}/scripts/check_meshes.py#L573-L581) includes the companion files in the expected set.

    ```python title="check_meshes.py" linenums="573"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:573:581"
    ```

    The [two common lists]({{ component_models_src_url }}/scripts/check_meshes.py#L537-L540) separate checks on bytes from those that need triangle coordinates.

    ```python title="check_meshes.py" linenums="537"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:537:540"
    ```

    [`file_checks()`]({{ component_models_src_url }}/scripts/check_meshes.py#L595-L600) inserts the format checks between those lists.

    ```python title="check_meshes.py" linenums="595"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:595:600"
    ```

    The [per-file loop]({{ component_models_src_url }}/scripts/check_meshes.py#L610-L619) reports a repeated read error once. When another check raises an exception, the loop records the check's name and continues.

    ```python title="check_meshes.py" linenums="610"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:610:619"
    ```

??? example "Checksums and license lines"

    The [checksum check]({{ component_models_src_url }}/scripts/check_meshes.py#L179-L188) reads the file once for both comparisons with the manifest.

    ```python title="check_meshes.py" linenums="179"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:179:188"
    ```

    The [notice check]({{ component_models_src_url }}/scripts/check_meshes.py#L520-L534) looks in the COLLADA header or reads the companion file for STL and glTF.

    ```python title="check_meshes.py" linenums="520"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:520:534"
    ```

??? example "The structure of the COLLADA files"

    The [document check]({{ component_models_src_url }}/scripts/check_meshes.py#L322-L339) tests the schema, unit, up axis and the order of the materials and scene nodes.

    ```python title="check_meshes.py" linenums="322"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:322:339"
    ```

    The [input checks]({{ component_models_src_url }}/scripts/check_meshes.py#L459-L484) count the positions and the normals of a mesh. Both numbers must be equal. Then they require a vertex input at offset 0 and a normal input at offset 1.

    ```python title="check_meshes.py" linenums="459"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:459:484"
    ```

    The [corner comparison]({{ component_models_src_url }}/scripts/check_meshes.py#L361-L382) reads the indices of the triangles. There must be two for each corner, one for the position and one for the normal. It separates the alternating indices and checks both their range and their equality.

    ```python title="check_meshes.py" linenums="361"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:361:382"
    ```

??? example "The structure of the glTF files"

    [`gltf_document()`]({{ component_models_src_url }}/scripts/check_meshes.py#L492-L500) checks the first bytes of the file: the format, its version and the length. It returns the description of the scene that follows them.

    ```python title="check_meshes.py" linenums="492"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:492:500"
    ```

    The [root rotation check]({{ component_models_src_url }}/scripts/check_meshes.py#L503-L517) compares the four components of a quaternion, a representation of rotation. The following comparisons check the names of the child nodes and materials.

    ```python title="check_meshes.py" linenums="503"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:503:517"
    ```

    For each dimensionless component, `np.allclose` allows an absolute difference up to `atol` + `rtol` × the magnitude of the expected value. The second and third components are both zero in the expected rotation, so only the absolute tolerance of 10⁻⁸ applies to them.

??? example "How the size is checked"

    The [readers]({{ component_models_src_url }}/scripts/check_meshes.py#L119-L141) return triangle corners in the mesh frame. Look for the rotation applied to glTF coordinates.

    ```python title="check_meshes.py" linenums="119"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:119:141"
    ```

    The [tolerances]({{ component_models_src_url }}/scripts/check_meshes.py#L66-L74) allow for rounding in the manifest and in the files.

    ```python title="check_meshes.py" linenums="66"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:66:74"
    ```

    The [geometry comparisons]({{ component_models_src_url }}/scripts/check_meshes.py#L191-L219) count the triangles, find the extremes on each axis and test the largest STL dimension.

    ```python title="check_meshes.py" linenums="191"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:191:219"
    ```

??? example "How missing and flipped triangles are found"

    [`check_same_triangles()`]({{ component_models_src_url }}/scripts/check_meshes.py#L277-L290) selects the STL for the same mesh as the reference for each comparison.

    ```python title="check_meshes.py" linenums="277"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:277:290"
    ```

    The [nearest vertex search and counts]({{ component_models_src_url }}/scripts/check_meshes.py#L253-L274) assign STL vertex numbers, count triangles and look for missing faces that reappear with the opposite winding.

    ```python title="check_meshes.py" linenums="253"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:253:274"
    ```

    The [closure check]({{ component_models_src_url }}/scripts/check_meshes.py#L293-L319) looks for repeated corners, then compares forward and backward edge counts.

    ```python title="check_meshes.py" linenums="293"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:293:319"
    ```

??? example "Two tests of the comparison: another order, a flipped triangle"

    The tests use a [solid with only four triangles]({{ component_models_src_url }}/tests/test_check_meshes.py#L31-L54). A second function flips one of them.

    ```python title="test_check_meshes.py" linenums="31"
    --8<-- "{{ component_models_src_raw }}/tests/test_check_meshes.py:31:54"
    ```

    In the [first test]({{ component_models_src_url }}/tests/test_check_meshes.py#L74-L76), the triangles come in another order and start at another corner. The check must find no difference.

    ```python title="test_check_meshes.py" linenums="74"
    --8<-- "{{ component_models_src_raw }}/tests/test_check_meshes.py:74:76"
    ```

    In the [second test]({{ component_models_src_url }}/tests/test_check_meshes.py#L82-L84), one triangle is flipped. The check must report one flipped triangle and nothing else.

    ```python title="test_check_meshes.py" linenums="82"
    --8<-- "{{ component_models_src_raw }}/tests/test_check_meshes.py:82:84"
    ```

## glTF validator

The `.glb` files have to follow the rules of their format, or a web page may refuse them. The [validator of the Khronos Group](https://github.com/KhronosGroup/glTF-Validator), which publishes the format, reads every file. A warning also fails the check. A mere note doesn't.

??? example "How the validator runs and how its results are counted"

    The [steps of the check]({{ component_models_src_url }}/.github/workflows/ci.yml#L69-L76) install the validator and give it all `.glb` files.

    ```yaml title="ci.yml" linenums="69"
    --8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:69:76"
    ```

    [`validate.js`]({{ component_models_src_url }}/scripts/gltf-validator/validate.js#L11-L27) prints the errors and warnings of each file and counts the files that have any.

    ```javascript title="validate.js" linenums="11"
    --8<-- "{{ component_models_src_raw }}/scripts/gltf-validator/validate.js:11:27"
    ```

## ROS builds: is everything installed?

A new file can be in the repository and still be missing on the robot, because ROS installs only what the build rules name. This check builds and installs the package in the three ways of the table. Then it goes through the installed files.

| Environment | Build | Lookup after sourcing the install |
|:--|:--|:--|
| ROS 1 Noetic with catkin | [`catkin_make_isolated`]({{ component_models_src_url }}/.github/workflows/ci.yml#L86-L90) | [`rospack find`]({{ component_models_src_url }}/.github/workflows/ci.yml#L91) |
| ROS 1 Noetic with colcon | [`colcon build`]({{ component_models_src_url }}/.github/workflows/ci.yml#L92-L96) | [`rospack find`]({{ component_models_src_url }}/.github/workflows/ci.yml#L97) |
| ROS 2 Humble with colcon | [`colcon build`]({{ component_models_src_url }}/.github/workflows/ci.yml#L98-L102) | [`ros2 pkg prefix`]({{ component_models_src_url }}/.github/workflows/ci.yml#L103) |

ROS must find the package. All meshes must be there, with the checksums from the installed manifest. The pages with the origins and sources must be there too, and they must match the ones in the repository byte for byte. A link from one of these pages to a file that wasn't installed is an error too. So is a file that is neither listed nor made by the build tool.

??? example "The three build and lookup commands"

    Each [matrix entry]({{ component_models_src_url }}/.github/workflows/ci.yml#L85-L103) pairs the build command with the lookup for that ROS version. Compare the three `setup` commands. Only the Noetic build with colcon needs an installer. The other two run `true`, which succeeds without changing the container.

    ```yaml title="ci.yml" linenums="85"
    --8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:85:103"
    ```

    The [steps]({{ component_models_src_url }}/.github/workflows/ci.yml#L107-L119) are the same for all three. They run `setup`, `build` and `find` from the matrix entry, then the script that checks the installed files. `source` makes ROS known to the shell before the build, and the installed package before the lookup.

    ```yaml title="ci.yml" linenums="107"
    --8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:107:119"
    ```

??? example "How the Noetic container gets colcon"

    [`install_noetic_colcon.sh`]({{ component_models_src_url }}/scripts/install_noetic_colcon.sh#L4-L20) checks the SHA-256 checksum of the `ros-apt-source` package for Ubuntu Focal before removing the snapshot source. If the checksum matches, the script installs the new source, updates the package lists and installs `python3-colcon-common-extensions`.

    ```bash title="install_noetic_colcon.sh" linenums="4"
    --8<-- "{{ component_models_src_raw }}/scripts/install_noetic_colcon.sh:4:20"
    ```

??? example "How the installed files are compared"

    Both entries in [`BUILD_TOOL_FILES`]({{ component_models_src_url }}/scripts/check_install.py#L52-L68) allow the scripts in `COLCON_PACKAGE`. The ROS 1 entry also allows `COLCON_HOOKS_ROS1`. The ROS 2 entry also allows `AMENT_FILES`.

    ```python title="check_install.py" linenums="52"
    --8<-- "{{ component_models_src_raw }}/scripts/check_install.py:52:68"
    ```

    The [inventory and checks]({{ component_models_src_url }}/scripts/check_install.py#L316-L343) start with the installed manifest. Follow the set of readable paths to the checksum and link checks.

    ```python title="check_install.py" linenums="316"
    --8<-- "{{ component_models_src_raw }}/scripts/check_install.py:316:343"
    ```

    The [first two checks]({{ component_models_src_url }}/scripts/check_install.py#L204-L218) compare the names of the files and look for entries that can't be read as a file.

    ```python title="check_install.py" linenums="204"
    --8<-- "{{ component_models_src_raw }}/scripts/check_install.py:204:218"
    ```

    Every installed mesh must have the [checksum from the manifest]({{ component_models_src_url }}/scripts/check_install.py#L229-L242).

    ```python title="check_install.py" linenums="229"
    --8<-- "{{ component_models_src_raw }}/scripts/check_install.py:229:242"
    ```

    The [pages with the origins and sources]({{ component_models_src_url }}/scripts/check_install.py#L264-L279) must be the same as in the checkout, byte for byte.

    ```python title="check_install.py" linenums="264"
    --8<-- "{{ component_models_src_raw }}/scripts/check_install.py:264:279"
    ```

    The [link filter]({{ component_models_src_url }}/scripts/check_install.py#L298-L308) drops the fragment after `#`, skips empty paths and URL schemes, then resolves the remaining paths relative to the installed page.

    ```python title="check_install.py" linenums="298"
    --8<-- "{{ component_models_src_raw }}/scripts/check_install.py:298:308"
    ```

## Code style

flake8 allows 99 characters in a line and checks the format of the Python files. mypy asks for the type of every parameter and every return value. Both have to pass.

??? example "The two commands and their settings"

    The [steps of the check]({{ component_models_src_url }}/.github/workflows/ci.yml#L131-L136) run both tools on the same three folders.

    ```yaml title="ci.yml" linenums="131"
    --8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:131:136"
    ```

    Read [`max-line-length` and `disallow_untyped_defs`]({{ component_models_src_url }}/setup.cfg#L8-L21) to identify the two checks.

    ```ini title="setup.cfg" linenums="8"
    --8<-- "{{ component_models_src_raw }}/setup.cfg:8:21"
    ```

## Unit tests: does the caster have the right size?

The checks so far compare files with files. They would pass a caster whose wheel misses its axle, as long as all files agree. The unit tests compare the shapes with the readings and the design instead. They run as the last step of the check "Mesh checks".

The next four examples check the caster's size, and a fifth checks its picture. Each one starts with a mistake. The tests build the caster's three pieces once and put the wheel on the fork's axle. A length may differ by 0.001 mm from the expected one.

### The screw holes are in the wrong place

The caliper measured 28.5 mm and 34.5 mm over the outside of two screw heads. Somebody might take these numbers for the distance between the holes. That is one head too much, because half a head sticks out on each side. The [test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L86-L96) therefore subtracts the head's 5 mm and expects the standoffs 23.5 mm and 29.5 mm apart.

```python title="test_swivel_caster_25mm.py" linenums="86"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:86:96"
```

### The axle is too far back

Suppose the fork and the wheel use the same wrong number for the axle. They still fit together perfectly. Only a comparison with the readings shows the mistake. The [test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L387-L392) takes the middle of the axle in the finished fork. It has to lie 14.3 mm behind the line around which the fork turns. The test calculates this number again from its own copy of the caliper readings. The 14.3 mm are an [estimate from three readings](generators.md#where-the-wheel-sits-under-the-robot), so the test can't say whether the real axle lies there.

```python title="test_swivel_caster_25mm.py" linenums="387"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:387:392"
```

### The wheel sits at the wrong height

A wheel of the right diameter can still be too high or too low. The [test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L211-L223) checks both: the diameter of 25.5 mm and the 45 mm from the ends of the standoffs to the bottom of the wheel.

```python title="test_swivel_caster_25mm.py" linenums="211"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:211:223"
```

### The wheel scrapes

The wheel needs room in its fork. The figure shows the three gaps.

--8<-- "includes/component-models-gaps.html"

The numbers are the gaps of the design, not readings. A test that only looks for overlap isn't enough. Two pieces that just touch don't overlap either, and the wheel would still scrape. So the overlap must be exactly zero, and the [two tests]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L519-L527) also measure the smallest distance: 0.4 mm to the steel of the fork and 0.1 mm to the axle.

```python title="test_swivel_caster_25mm.py" linenums="519"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:519:527"
```

A [third test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L345-L349) measures the 0.75 mm between the wheel and the bridge above it.

```python title="test_swivel_caster_25mm.py" linenums="345"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:345:349"
```

Without that gap, the generator has to [stop with a message](generators.md#dimensions-that-cant-work). A [fourth test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L424-L428) lowers the bridge onto the wheel and expects this message.

```python title="test_swivel_caster_25mm.py" linenums="424"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:424:428"
```

??? example "The measurements that the tests use"

    The [caliper readings]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L18-L34) include the span from the plate's front long edge to the back of the tread. The tests use the readings to estimate the trail and calculate the hole spacing and the gap between the arms.

    ```python title="test_swivel_caster_25mm.py" linenums="18"
    --8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:18:34"
    ```

    The [design clearances]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L38-L40) distinguish the gap beside the hub from the radial gap around the axle.

    ```python title="test_swivel_caster_25mm.py" linenums="38"
    --8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:38:40"
    ```

    The [probe settings]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L49-L51) place a typical probe 0.2 mm outside an expected face. The allowed error in the distance is 0.001 mm. This tolerance applies to the solid geometry and says nothing about the caliper's accuracy.

    ```python title="test_swivel_caster_25mm.py" linenums="49"
    --8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:49:51"
    ```

??? example "How the tests measure a distance"

    The [distance helpers]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L73-L84) use different inputs. `assert_distance()` compares the distance from a point to the nearest surface with the expected distance. `distance()` returns the shortest distance between the placed wheel and the chosen group of fork solids.

    ```python title="test_swivel_caster_25mm.py" linenums="73"
    --8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:73:84"
    ```

??? example "All tests of the 25 mm caster"

    The table groups the 42 cases by what they check.

    | Cases | What the tests do | Expected result |
    |--:|:--|:--|
    | 8 | [Locate the standoffs, bores, plate, kingpin and screw heads]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L86-L173) | Four centres at the inferred spacing, through holes in the lugs, blind bores in the standoffs, the specified outline, rounds and recesses. |
    | 3 | [Probe the stepped cap and the underside of the cup, then position the fork]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L175-L209) | The cap leaves the lower head exposed. A wider step would reach steel. The single valid fork solid clears the fixed steel by more than 0.001 mm. |
    | 6 | [Read the placed wheel's bounds and probe both sides]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L211-L281) | The diameter and overall height match the readings. The hub projects past the recessed faces. The crown falls away to the rounded shoulders. |
    | 7 | [Probe the arm faces, flares, folds, bridge faces and bends, then check the trimmed outline]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L283-L385) | The flat arms have the measured span and thickness. Probes on opposite sides of each [flared face]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#fork-and-axle) find steel and free space. The bridge clears the tread. |
    | 1 | [Locate the axle centre along x]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L387-L392) | The distance behind the swivel axis matches the [estimated trail of 14.3 mm](#the-axle-is-too-far-back) within 0.001 mm. |
    | 2 | [Probe both axle ends]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L394-L422) | The 9.3 mm end has a shoulder and dome on the negative y side. The 7 mm end has a recessed centre on the positive y side. The [side assignments and shapes are estimates]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#fork-and-axle). |
    | 13 | [Substitute incompatible dimensions]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L424-L517) | The constructor or build rejects interference, misplaced arms, impossible bends, a cap too deep or wide, an oversized axle round or incompatible tread and dish shapes. Each case checks the error message. |
    | 2 | [Intersect the placed wheel with the steel and axle separately]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L519-L527) | Both shared volumes are exactly zero. The distances must also match the design clearances. |

### The picture shows the wrong place

The [pictures of the parts](generators.md#write-the-files-and-check-them) are drawn from the same files, but a script puts the three pieces together. A wrong number there gives a picture of a caster that doesn't exist. The [test]({{ component_models_src_url }}/tests/test_registrations.py#L42-L52) compares the places in the script with the generator's parameters, for both casters. It doesn't look at the picture itself.

```python title="test_registrations.py" linenums="42"
--8<-- "{{ component_models_src_raw }}/tests/test_registrations.py:42:52"
```

??? example "The holes and the mounting plane in the picture of the origin"

    A [second test]({{ component_models_src_url }}/tests/test_registrations.py#L54-L66) compares the marked holes, the mounting plane and the labels with the same parameters.

    ```python title="test_registrations.py" linenums="54"
    --8<-- "{{ component_models_src_raw }}/tests/test_registrations.py:54:66"
    ```

## All test files

The package has **268 test cases** in 16 files. A method that two test classes inherit counts once for each class. The names and docstrings in the files explain each case.

| Cases | Test file and what its cases check |
|--:|:--|
| 9 | [`test_board_parts.py`]({{ component_models_src_url }}/tests/test_board_parts.py): contact rows on shifted connector tongues, openings and material errors. |
| 39 | [`test_check_install.py`]({{ component_models_src_url }}/tests/test_check_install.py): files in the checkout and installation, their contents, links, file types and read errors. |
| 10 | [`test_check_meshes.py`]({{ component_models_src_url }}/tests/test_check_meshes.py): rounding, face counts, positions and winding in [triangle comparisons](#mesh-checks-is-every-file-a-sound-mesh). |
| 20 | [`test_collada_normals.py`]({{ component_models_src_url }}/tests/test_collada_normals.py): corner indices, references to position and normal arrays, and error messages. |
| 37 | [`test_dg01d_e_gearmotor.py`]({{ component_models_src_url }}/tests/test_dg01d_e_gearmotor.py): limits on gearmotor dimensions, the shapes of the housing, shaft and fittings, and their materials. |
| 21 | [`test_generators_command.py`]({{ component_models_src_url }}/tests/test_generators_command.py): part selection, [reference files](#the-check-leaves-your-files-alone), temporary paths and ways to start worker processes. |
| 5 | [`test_gltf_colours.py`]({{ component_models_src_url }}/tests/test_gltf_colours.py): conversion to linear colour values while keeping the original opacity. |
| 16 | [`test_jetson_nano.py`]({{ component_models_src_url }}/tests/test_jetson_nano.py): connector openings and how the module and fasteners sit on the board. |
| 10 | [`test_mesh_export.py`]({{ component_models_src_url }}/tests/test_mesh_export.py): surface order, triangle groups, rail colours and errors in material classification. |
| 6 | [`test_millimetre_checker.py`]({{ component_models_src_url }}/tests/test_millimetre_checker.py): file selection, missing or extra files and unknown part names. |
| 10 | [`test_port_depths.py`]({{ component_models_src_url }}/tests/test_port_depths.py): distance to the first solid inside a port and the shape of the USB-C tongue. |
| 7 | [`test_registrations.py`]({{ component_models_src_url }}/tests/test_registrations.py): a view, one overview entry, a frame figure, both pictures, a provenance page and a README link for each part. The [caster examples](#the-picture-shows-the-wrong-place) check placements and frame drawings. |
| 2 | [`test_rplidar_a1.py`]({{ component_models_src_url }}/tests/test_rplidar_a1.py): connector material order and rejection of a misspelled material key. |
| 3 | [`test_swivel_caster.py`]({{ component_models_src_url }}/tests/test_swivel_caster.py): the generator must reject a gap between the fork arms narrower than the hub. Two checks of the [wheel's gaps](#the-wheel-scrapes), to the fork's steel and to the axle, use the 30 mm caster's own dimensions. |
| 42 | [`test_swivel_caster_25mm.py`]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py): mounting, dimensions, frames, axle position, interference and invalid geometry on the [25 mm caster](#unit-tests-does-the-caster-have-the-right-size). |
| 31 | [`test_tt_motor_wheel_65mm.py`]({{ component_models_src_url }}/tests/test_tt_motor_wheel_65mm.py): hub, rim, fins and pin seats on the drive wheel, including detection of damaged features. |

??? example "How 17 test methods give 21 generator command cases"

    The [two subclasses]({{ component_models_src_url }}/tests/test_generators_command.py#L325-L357) each inherit two tests of temporary paths through symbolic links. The `spawn` and `forkserver` start methods therefore add four runs to the 17 tests defined in the file.

    ```python title="test_generators_command.py" linenums="325"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:325:357"
    ```
