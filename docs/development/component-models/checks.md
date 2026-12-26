# Component Model Checks

A wrong model can look right. Perhaps the wheel sits a few millimetres too low, a triangle is missing on the far side, or a file was never installed. On every pull request, the checks of [`robot_component_models`]({{ component_models_src_url }}/README.md) look for such mistakes.

Each part in the package has a script that builds it, its [generator](generators.md). The generator writes the part's [mesh](index.md#a-mesh-is-a-surface-of-triangles), a surface made of triangles, in several file formats. For a new part, there are two kinds of checks:

- **Shared checks:** these exist already. They cover your part once you have added it to the lists of the generators and the pictures and have written its files. The mesh checker reads every mesh file and finds a damaged one. The registration tests find a missing picture or a missing page. Both are among [the commands that you run on your PC](generators.md#write-the-files-and-check-them). The ROS builds find a file that isn't installed. They run on your pull request.
- **A check that you write:** the shared checks don't know what your part really looks like. When you [add a part](generators.md#add-a-part), you write a check of a property that a reader can see, and compare it with its source. For a laser scanner, this can be the diameter of the base or the number of mounting holes from the data sheet.

This page says what each check catches, how it works and what to do when it fails. [Component Models](index.md) shows how to use the parts. The checks compare files and shapes with numbers. They can't tell you whether a part fits a real robot.

## Which check failed?

The names in the first column are the ones on your pull request. Open the failed check there and look for the step that failed. Its message usually names the file or the test.

| Check | The mistake it catches | What to do first |
|:--|:--|:--|
| [Regenerate meshes](#regenerate-meshes-do-the-files-come-from-the-generator) | The files in `meshes/` aren't the ones that the generators write. | Look which files differ. If you expected the change, write all files again [in the container]({{ component_models_src_url }}/CONTRIBUTING.md#the-generator-environment-in-a-container) and commit them with the [manifest]({{ component_models_src_url }}/meshes/manifest.yaml). If not, find the cause in the generator first. |
| [Mesh checks](#mesh-checks-is-every-file-a-sound-mesh) | A mesh is damaged, or a part has [the wrong size](#unit-tests-does-the-caster-have-the-right-size). | Run the failed script or test on your PC. Its message names the file or the two numbers that differ. Change a reading in a test only if its source says so. |
| [glTF validator](#gltf-validator) | A `.glb` file breaks the rules of its format. | Write the named file again. If the validator reports the same error or warning for the new file, look at the code that writes it. |
| [ROS noetic, catkin](#ros-builds-is-everything-installed)<br>ROS noetic, colcon<br>ROS humble, colcon | The package doesn't build, or a file is missing from the installed package. | If the build failed, read its message. Otherwise compare the names in the log with the install rules in [`CMakeLists.txt`]({{ component_models_src_url }}/CMakeLists.txt). |
| [Code style](#code-style) | The Python code breaks a style rule, or a function doesn't say which types it takes and returns. | Run [flake8 and mypy]({{ component_models_src_url }}/CONTRIBUTING.md#the-code-style-check) on your PC. |

[Run CI's checks locally]({{ component_models_src_url }}/CONTRIBUTING.md#run-cis-checks-locally) has the commands for most of these checks. The [workflow file]({{ component_models_src_url }}/.github/workflows/ci.yml) defines them all.

## Regenerate meshes: do the files come from the generator?

It is easy to change a generator and to forget to write its files again. It is just as easy to repair a file by hand. In both cases, the files in the repository aren't the ones that the generator writes.

This check therefore builds all parts from scratch and compares every file with the one in the repository, byte by byte. It does so twice, because a generator that writes something else each time is a mistake too. The [steps of the check]({{ component_models_src_url }}/.github/workflows/ci.yml#L31-L34) named "first run" and "second run" start the same command:

```yaml title="ci.yml" linenums="31"
--8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:31:34"
```

Only the files are compared, so a correct change can fail as well. Another operating system can cut a surface into slightly different triangles. The check therefore always runs in the same container. Write your files [in this container]({{ component_models_src_url }}/CONTRIBUTING.md#the-generator-environment-in-a-container) too before you open a pull request.

After a failure, the workflow keeps the files that it has written under the name `regenerated-meshes`. Download them to see the difference.

??? example "All steps of the check"

    The [whole check]({{ component_models_src_url }}/.github/workflows/ci.yml#L21-L46) always starts from the same container image, which it names by its checksum. A checksum is a number calculated from the contents of a file, so another image would have another one. After the two runs, three steps check the [files in millimetres](#files-in-millimetres). The last step runs only after a failure and keeps the files.

    ```yaml title="ci.yml" linenums="21"
    --8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:21:46"
    ```

??? example "How the files are compared"

    The [generation step]({{ component_models_src_url }}/generators/__main__.py#L152-L157) builds all parts in a separate folder. `generated` is the list of the files that they consist of: the meshes and the license files beside them. `text` is the new manifest.

    ```python title="__main__.py" linenums="152"
    --8<-- "{{ component_models_src_raw }}/generators/__main__.py:152:157"
    ```

    The [comparison]({{ component_models_src_url }}/generators/__main__.py#L158-L170) then looks for four problems, in this order: a file with different content, a file that no generator writes, a file that is missing in `meshes/`, and a manifest with different text. Two files have the same content when their SHA-256 checksums are equal.

    ```python title="__main__.py" linenums="158"
    --8<-- "{{ component_models_src_raw }}/generators/__main__.py:158:170"
    ```

    [`check()`]({{ component_models_src_url }}/generators/__main__.py#L186-L189) prints every difference. A single one is enough for the exit code 1, which makes the step fail.

    ```python title="__main__.py" linenums="186"
    --8<-- "{{ component_models_src_raw }}/generators/__main__.py:186:189"
    ```

### The check leaves your files alone

A check that repairs what it finds would hide the mistake. A [unit test]({{ component_models_src_url }}/tests/test_generators_command.py#L244-L250) makes sure that this check changes nothing. The test changes a file on purpose, the license file beside a mesh, and runs the check. The check must report this file and leave it as it is.

```python title="test_generators_command.py" linenums="244"
--8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:244:250"
```

??? example "The changed file and the copy of the repository"

    [`setUpClass()`]({{ component_models_src_url }}/tests/test_generators_command.py#L100-L112) prepares a small copy of the repository in a temporary folder. The copy has only one part, the camera, so that the tests run quickly. Its mesh files are written once and serve all tests.

    ```python title="test_generators_command.py" linenums="100"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:100:112"
    ```

    [`setUp()`]({{ component_models_src_url }}/tests/test_generators_command.py#L119-L131) gives each test a fresh copy of this small repository. It writes a marker into the license file, which is the change that the check has to find. Then it records the content of `meshes/` and the times of its folders.

    ```python title="test_generators_command.py" linenums="119"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:119:131"
    ```

??? example "How the test notices a changed file"

    [`assert_reference_unchanged()`]({{ component_models_src_url }}/tests/test_generators_command.py#L137-L144) compares the files and the times of the folders with the record from before the check. Both must be the same.

    ```python title="test_generators_command.py" linenums="137"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:137:144"
    ```

    [`snapshot()` and `folder_times()`]({{ component_models_src_url }}/tests/test_generators_command.py#L59-L92) make this record. `snapshot()` notes every folder, the checksum of every file and the target of every symbolic link. `folder_times()` notes when each folder last changed. The times are needed for one case that the checksums miss: a command writes a file into the folder and deletes it again.

    ```python title="test_generators_command.py" linenums="59"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:59:92"
    ```

### Files in millimetres

Gazebo Classic can treat two corners as one if they are less than 0.001 apart in x, in y and in z, counted in the unit of the file. In a file in metres, that is a whole millimetre. Small holes then look deformed in a close-up. The picture shows a hole in the camera board twice: on the left from the file in metres, on the right from a file in millimetres.

![The same mounting hole twice: ragged from the file in metres, round from the file in millimetres]({{ component_models_src_raw }}/docs/images/millimetre_collada_camera_hole.png){ width="900" height="518" loading="lazy" }

For close-ups, the generators can write a second set of files in millimetres. The part keeps its size, because each file says which unit its numbers have. The [check]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L111-L173) compares both sets. Each number for a position must be 1000 times the original, apart from rounding in the seventh digit. Only the unit and these numbers may differ. The rest of the file must be the same.

??? example "How the two sets are compared"

    The [runner]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L194-L210) first looks for files that are missing or that don't belong there. Then it takes each file in millimetres together with its original in `meshes/` and compares three things: the unit, the positions and everything else. One problem makes the check fail.

    ```python title="check_millimetre_collada.py" linenums="194"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:194:210"
    ```

    The [unit definitions]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L44-L51) hold the factor of 1000 and the allowed difference. The files store seven digits of each number, so a number in millimetres can differ slightly from 1000 times the number in metres.

    ```python title="check_millimetre_collada.py" linenums="44"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:44:51"
    ```

    These [three functions]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L111-L144) check the list of files, the unit that each file declares, and the positions. For the positions, both files must first have the same lists, with the same names.

    ```python title="check_millimetre_collada.py" linenums="111"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:111:144"
    ```

    The rest of [`check_positions()`]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L145-L162) multiplies the original numbers by 1000 and compares them with the ones in the new file. It also reports a list of another length and a value that isn't a usable number, such as infinity.

    ```python title="check_millimetre_collada.py" linenums="145"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:145:162"
    ```

??? example "How everything else is compared"

    The [last comparison]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L165-L173) removes the unit and the positions from both files and compares what is left. It must be the same, byte for byte.

    ```python title="check_millimetre_collada.py" linenums="165"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:165:173"
    ```

    [`text_without_unit_and_positions()`]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L98-L105) does the removing. It works on a copy, so the files stay as they are.

    ```python title="check_millimetre_collada.py" linenums="98"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:98:105"
    ```

The command that writes these files accepts only a folder that doesn't exist yet, so that it never replaces a file. [`check_millimetre_option.py`]({{ component_models_src_url }}/scripts/check_millimetre_option.py) tries the folders that it has to refuse, such as one inside `meshes/`, a folder that exists already, or a link to one. Each attempt runs on a copy of the generators and the meshes, with a work folder beside them. For a refused folder, the command must exit with code 2 and leave the copied meshes and the work folder unchanged.

??? example "The cases and the copy for each case"

    All cases use the [camera]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L42-L48), because it has the fewest triangles and is quick to write. When the command refuses a folder, it must end with code 2, `USAGE_ERROR`. When it succeeds, it must end with code 0 and print the line in `WRITTEN_ONE_FILE`.

    ```python title="check_millimetre_option.py" linenums="42"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:42:48"
    ```

    The list [`REFUSED`]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L204-L217) names the folders that the command has to refuse. Each name is a function that prepares its folder. `NEW_ENTRIES` names what the command may create when the folder is new: the folders and one file.

    ```python title="check_millimetre_option.py" linenums="204"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:204:217"
    ```

    [`main()`]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L279-L296) runs one case for every folder in the list. Then it adds three cases in which the command must succeed because the folder is new. In the last of them, the command names the part twice and must still write it only once. One failed case makes the check fail.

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

    [`check_refusal()`]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L223-L236) expects the exit code 2. It also compares the copied meshes and the work folder before and after the command. Nothing in them may have changed.

    ```python title="check_millimetre_option.py" linenums="223"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:223:236"
    ```

    For a new folder, [`check_new_folder()`]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L239-L263) expects exactly one new file, also when the command names the part twice.

    ```python title="check_millimetre_option.py" linenums="239"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:239:263"
    ```

## Mesh checks: is every file a sound mesh?

This check reads the finished files again. It uses other libraries than the generators, so it can find mistakes that happened while a file was written. It can't find a wheel that misses its axle, because the files of the wheel and the fork are both sound. The [unit tests](#unit-tests-does-the-caster-have-the-right-size) look for that. The check finds four main kinds of mistakes.

**A file is missing, left over or changed:** the [manifest]({{ component_models_src_url }}/meshes/manifest.yaml) has the size and the checksum of every mesh file, and the names of the license files beside them. The folder `meshes/` must hold these files, the manifest and nothing else.

**A triangle is missing:** the surface then has a hole. In a closed surface, every edge has a triangle on both sides. The check goes through all edges of the STL file and reports when one has a triangle on one side only.

**A triangle is flipped:** a triangle has a front and a back. The order of its corners decides which is which: seen from the front, they run counterclockwise.

--8<-- "includes/component-models-winding.html"

Some viewers draw only the front. A flipped triangle then looks like a hole, although its corners are in the right place. The check therefore compares the three files of a mesh with each other. All three must have the same triangles with the same order of corners, their **winding**. It doesn't matter which corner comes first or in which order a file lists its triangles.

**The size is wrong:** a part is a thousand times too large when the numbers in its file are millimetres and a program reads them as metres. The longest side of every STL file must be between 5 mm and 0.5 m. The outer dimensions must also match the manifest to about a thousandth of a millimetre.

??? example "How the script goes through the files"

    The [steps of the check]({{ component_models_src_url }}/.github/workflows/ci.yml#L58-L64) install the Python packages of the generators and start the script. The last step runs the [unit tests](#unit-tests-does-the-caster-have-the-right-size). The check has a container of its own, from the same image as [Regenerate meshes](#regenerate-meshes-do-the-files-come-from-the-generator).

    ```yaml title="ci.yml" linenums="58"
    --8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:58:64"
    ```

    The [runner]({{ component_models_src_url }}/scripts/check_meshes.py#L627-L635) reads the manifest, loads the rules of the COLLADA format and checks which files are in the folder. Then it checks one file after the other. Any problem makes the check fail.

    ```python title="check_meshes.py" linenums="627"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:627:635"
    ```

    The rules of the COLLADA format come as a file, the schema. [`collada_schema()`]({{ component_models_src_url }}/scripts/check_meshes.py#L546-L557) downloads this file once. It compares the checksum on every run, so a damaged or changed copy is noticed.

    ```python title="check_meshes.py" linenums="546"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:546:557"
    ```

    [`check_folder_contents()`]({{ component_models_src_url }}/scripts/check_meshes.py#L573-L581) compares the files in `meshes/` with the ones in the manifest, including the license files. It reports every file that is missing and every file that doesn't belong there.

    ```python title="check_meshes.py" linenums="573"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:573:581"
    ```

    Every file goes through [these checks]({{ component_models_src_url }}/scripts/check_meshes.py#L537-L540). The first list looks at the file as a whole: its checksum and its license. The second list looks at the triangles.

    ```python title="check_meshes.py" linenums="537"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:537:540"
    ```

    [`file_checks()`]({{ component_models_src_url }}/scripts/check_meshes.py#L595-L600) adds the checks for one format in between: two for COLLADA files (`.dae`) and one for glTF files (`.glb`).

    ```python title="check_meshes.py" linenums="595"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:595:600"
    ```

    [This loop]({{ component_models_src_url }}/scripts/check_meshes.py#L610-L619) runs the checks for one file. A file that can't be read is reported once and not again by every check. If a check stops with an error of its own, the loop notes which one it was and goes on with the next.

    ```python title="check_meshes.py" linenums="610"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:610:619"
    ```

??? example "Checksums and license lines"

    The [checksum check]({{ component_models_src_url }}/scripts/check_meshes.py#L179-L188) compares the SHA-256 checksum and the size of the file with the manifest.

    ```python title="check_meshes.py" linenums="179"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:179:188"
    ```

    [`check_license()`]({{ component_models_src_url }}/scripts/check_meshes.py#L520-L534) looks for the copyright line and the license line. A COLLADA file has them at its beginning. An STL or glTF file has them in a second file beside it, whose name ends in `.license`.

    ```python title="check_meshes.py" linenums="520"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:520:534"
    ```

??? example "The structure of the COLLADA files"

    The [document check]({{ component_models_src_url }}/scripts/check_meshes.py#L322-L339) tests whether the file follows the rules of the format, uses metres and has z as the upward axis. The names of the materials and of the pieces must be the ones in the manifest, in the same order.

    ```python title="check_meshes.py" linenums="322"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:322:339"
    ```

    The COLLADA files of this package store two lists for each piece of a mesh: the positions of the corners, and the normals, which are the directions that the surface faces there. This [part of the check]({{ component_models_src_url }}/scripts/check_meshes.py#L459-L484) requires one normal for each position. For each corner of a triangle, the file must name the position first and the normal second.

    ```python title="check_meshes.py" linenums="459"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:459:484"
    ```

    The file names a position and a normal by their number in the lists. The [last part]({{ component_models_src_url }}/scripts/check_meshes.py#L361-L382) reads these pairs of numbers for all corners. A number must not be larger than its list allows, and both numbers of a corner must be the same.

    ```python title="check_meshes.py" linenums="361"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:361:382"
    ```

??? example "The structure of the glTF files"

    [`gltf_document()`]({{ component_models_src_url }}/scripts/check_meshes.py#L492-L500) reads the start of the file. It has to say that this is a glTF file of version 2 and how long the file is. The function then reads the next part, a description of the scene in the format JSON, and returns it as a Python dictionary.

    ```python title="check_meshes.py" linenums="492"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:492:500"
    ```

    In glTF, y points up, and in ROS, z does. The file therefore has to turn the whole part by a quarter turn. [`check_gltf()`]({{ component_models_src_url }}/scripts/check_meshes.py#L503-L517) compares this rotation with the expected one. Both are written as a quaternion, four numbers that describe a rotation. Then the function compares the names of the pieces and materials with the manifest.

    ```python title="check_meshes.py" linenums="503"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:503:517"
    ```

    `np.allclose()` allows a tiny difference for rounding: 10⁻⁸ plus 10⁻⁵ times the expected number without its sign. Two of the four numbers are expected to be zero, so only the 10⁻⁸ applies to them.

??? example "How the size is checked"

    Three [functions]({{ component_models_src_url }}/scripts/check_meshes.py#L119-L141), one for each format, read the corners of all triangles. The one for glTF turns the part back, so that z points up as in the other two files. After that, the three files can be compared.

    ```python title="check_meshes.py" linenums="119"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:119:141"
    ```

    The files and the manifest round their numbers. [Two constants]({{ component_models_src_url }}/scripts/check_meshes.py#L66-L74) say how large a difference may be, in metres.

    ```python title="check_meshes.py" linenums="66"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:66:74"
    ```

    The [geometry comparisons]({{ component_models_src_url }}/scripts/check_meshes.py#L191-L219) count the triangles, compare the smallest and largest x, y and z with the manifest, and test the longest side of the STL file.

    ```python title="check_meshes.py" linenums="191"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:191:219"
    ```

??? example "How missing and flipped triangles are found"

    [`check_same_triangles()`]({{ component_models_src_url }}/scripts/check_meshes.py#L277-L290) compares a COLLADA or glTF file with the STL file of the same mesh.

    ```python title="check_meshes.py" linenums="277"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:277:290"
    ```

    The [comparison]({{ component_models_src_url }}/scripts/check_meshes.py#L253-L274) gives every corner of the STL file a number. For each corner of the other file, it looks for the STL corner at the same place, with an allowed difference of 0.0002 mm, and takes its number. A triangle is then just three numbers, and the two files can be compared triangle by triangle. If a triangle is missing and the same three corners occur in the opposite order, the triangle is flipped.

    ```python title="check_meshes.py" linenums="253"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:253:274"
    ```

    [`check_closed()`]({{ component_models_src_url }}/scripts/check_meshes.py#L293-L319) looks for holes in the STL file. Two triangles that share an edge run along it in opposite directions. The function counts every edge in both directions. If the counts differ, a triangle may be missing, flipped or there twice. It also reports triangles that have collapsed because two of their corners lie at the same point.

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

The `.glb` files have to follow the rules of their format, or a web page may refuse them. The [validator of the Khronos Group](https://github.com/KhronosGroup/glTF-Validator), which publishes the format, reads every file. A warning also fails the check. A message that is only for information doesn't.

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

A new file can be in the repository and still be missing on the robot, because ROS installs only what the build rules name. This check builds and installs the package in the three environments of the table. Then it goes through the installed files.

| Environment | Command that builds and installs | Command that finds the installed package |
|:--|:--|:--|
| ROS 1 Noetic with catkin | [`catkin_make_isolated`]({{ component_models_src_url }}/.github/workflows/ci.yml#L86-L90) | [`rospack find`]({{ component_models_src_url }}/.github/workflows/ci.yml#L91) |
| ROS 1 Noetic with colcon | [`colcon build`]({{ component_models_src_url }}/.github/workflows/ci.yml#L92-L96) | [`rospack find`]({{ component_models_src_url }}/.github/workflows/ci.yml#L97) |
| ROS 2 Humble with colcon | [`colcon build`]({{ component_models_src_url }}/.github/workflows/ci.yml#L98-L102) | [`ros2 pkg prefix`]({{ component_models_src_url }}/.github/workflows/ci.yml#L103) |

ROS must find the package. All meshes must be there, with the checksums from the installed manifest. The pages with the origins and sources must be there too, and they must match the ones in the repository byte for byte. A link from one of these pages must not lead to a file that wasn't installed. An extra file is an error too. The only exceptions are files that a build tool is known to add, and the check has a list of them.

??? example "The three build and lookup commands"

    The workflow has [one entry for each environment]({{ component_models_src_url }}/.github/workflows/ci.yml#L85-L103). `build` is the command that builds and installs the package, and `find` is the command that looks for it afterwards. `setup` prepares the container. Only Noetic with colcon needs this, because colcon isn't installed there. The other two run `true`, a command that does nothing.

    ```yaml title="ci.yml" linenums="85"
    --8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:85:103"
    ```

    The [steps]({{ component_models_src_url }}/.github/workflows/ci.yml#L107-L119) are the same for all three. They run the environment's own `setup`, `build` and `find`, then the script that checks the installed files. `source` makes ROS known to the shell before the build, and the installed package before the lookup.

    ```yaml title="ci.yml" linenums="107"
    --8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:107:119"
    ```

??? example "How the Noetic container gets colcon"

    [`install_noetic_colcon.sh`]({{ component_models_src_url }}/scripts/install_noetic_colcon.sh#L4-L20) installs colcon. The container gets its ROS packages from the Noetic snapshot, a fixed archive. The script replaces this source with the server `packages.ros.org`. It downloads the package `ros-apt-source`, which contains the new address, and compares its checksum. Then it removes the old address, installs the downloaded package and gets colcon with apt.

    ```bash title="install_noetic_colcon.sh" linenums="4"
    --8<-- "{{ component_models_src_raw }}/scripts/install_noetic_colcon.sh:4:20"
    ```

??? example "How the installed files are compared"

    A build tool adds files of its own to the installed package. [`BUILD_TOOL_FILES`]({{ component_models_src_url }}/scripts/check_install.py#L52-L68) lists the ones that are allowed, for ROS 1 and for ROS 2. Any other file that the package doesn't need is an error.

    ```python title="check_install.py" linenums="52"
    --8<-- "{{ component_models_src_raw }}/scripts/check_install.py:52:68"
    ```

    The [script]({{ component_models_src_url }}/scripts/check_install.py#L316-L343) reads the installed manifest and works out which files have to be there. It makes a list of the files that are there and runs the checks one after the other.

    ```python title="check_install.py" linenums="316"
    --8<-- "{{ component_models_src_raw }}/scripts/check_install.py:316:343"
    ```

    The [first two checks]({{ component_models_src_url }}/scripts/check_install.py#L204-L218) look for files that are missing or not expected, and for files that can't be read, such as a link that leads nowhere.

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

    The [link filter]({{ component_models_src_url }}/scripts/check_install.py#L298-L308) goes through the links of an installed page. It leaves out links to websites and links within the page. Every other link must lead to an installed file.

    ```python title="check_install.py" linenums="298"
    --8<-- "{{ component_models_src_raw }}/scripts/check_install.py:298:308"
    ```

## Code style

flake8 checks the format of the Python files. In this package, a line may have 99 characters. mypy checks that every function says which types it takes and returns, and that the code keeps to them. Both have to pass.

??? example "The two commands and their settings"

    The [steps of the check]({{ component_models_src_url }}/.github/workflows/ci.yml#L131-L136) run both tools on the same three folders.

    ```yaml title="ci.yml" linenums="131"
    --8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:131:136"
    ```

    The [settings]({{ component_models_src_url }}/setup.cfg#L8-L21) are in `setup.cfg`. `max-line-length` is the limit of 99 characters. `disallow_untyped_defs` makes mypy report a function without types.

    ```ini title="setup.cfg" linenums="8"
    --8<-- "{{ component_models_src_raw }}/setup.cfg:8:21"
    ```

## Unit tests: does the caster have the right size?

The checks so far compare files with files. Every file of a caster can be sound while the wheel misses its axle. The unit tests therefore compare the shapes with the caliper readings and the design. They run as the last step of the check "Mesh checks".

Each example starts with a mistake. The first four check the size of the 25 mm caster. The first one rounds the places of the standoffs to 0.001 mm and compares them exactly. In the others, a length may differ by 0.001 mm from the expected one. The fifth checks the caster's picture.

The tests of the 25 mm caster share one model. [`setUpClass()`]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L63-L71) builds the base, the fork and the wheel once and moves the wheel onto the fork's axle. `arms` is the steel of the fork without the axle:

```python title="test_swivel_caster_25mm.py" linenums="63"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:63:71"
```

### The standoffs are too far apart

On the real caster, a screw sits in the end of each standoff. The caliper measured 28.5 mm and 34.5 mm over the outside of two of these screw heads. Somebody might take these numbers for the distance between the standoffs. That is one head too much, because half a head sticks out on each side. The [test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L86-L96) therefore subtracts the head's 5 mm and expects the standoffs 23.5 mm and 29.5 mm apart. `POST_CENTRES` holds the four places. The readings only give the distances between them. The model centres the four standoffs on the line around which the fork turns.

```python title="test_swivel_caster_25mm.py" linenums="86"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:86:96"
```

### The axle is too far back

Suppose the fork and the wheel use the same wrong number for the axle. They still fit together perfectly. Only a comparison with the readings shows the mistake. The [test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L399-L404) takes the middle of the axle in the finished fork. It has to lie 14.3 mm behind the line around which the fork turns. The test calculates this number again from its own copy of the caliper readings. The 14.3 mm are an [estimate from three readings](generators.md#where-the-wheel-sits-under-the-robot), so the test can't say whether the real axle lies there.

```python title="test_swivel_caster_25mm.py" linenums="399"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:399:404"
```

### The wheel sits at the wrong height

A wheel of the right diameter can still be too high or too low. The [test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L223-L235) checks both: the diameter of 25.5 mm and the 45 mm from the ends of the standoffs to the bottom of the wheel. The last lines check the width of the tread, 12.71 mm. This reading is less certain, because the caliper may have touched the hub.

```python title="test_swivel_caster_25mm.py" linenums="223"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:223:235"
```

### The wheel scrapes

The wheel needs room in its fork: beside the hub, around the axle and above the tread. The figure shows these three gaps.

--8<-- "includes/component-models-gaps.html"

The numbers are the gaps of the design, not readings. A test that only looks for overlap isn't enough. Two pieces that just touch don't overlap either, and the wheel would still scrape. In the [two tests]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L531-L539), the overlap must therefore be exactly zero, and they also measure the smallest distance: 0.4 mm to the steel of the fork and 0.1 mm to the axle.

```python title="test_swivel_caster_25mm.py" linenums="531"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:531:539"
```

A [third test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L357-L361) checks the 0.75 mm above the wheel. It puts a point where the top of the tread has to be and measures the distance from there to the steel above it.

```python title="test_swivel_caster_25mm.py" linenums="357"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:357:361"
```

Without that gap, the generator has to [stop with a message](generators.md#dimensions-that-cant-work). A [fourth test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L436-L440) lowers the bridge until the gap above the tread is exactly zero, and expects the message `bridge must clear the tread`.

```python title="test_swivel_caster_25mm.py" linenums="436"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:436:440"
```

??? example "The measurements that the tests use"

    These [constants]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L18-L34) are the caliper readings, and two results from them: the places of the standoffs in `POST_CENTRES`, and the space between the arms of the fork in `INNER_ARM_SPAN`.

    ```python title="test_swivel_caster_25mm.py" linenums="18"
    --8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:18:34"
    ```

    The [gaps of the design]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L38-L40) are the 0.4 mm beside the hub and the 0.1 mm around the axle. The first one is calculated: half of the space between the arms minus half of the hub's width.

    ```python title="test_swivel_caster_25mm.py" linenums="38"
    --8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:38:40"
    ```

    To find out whether a face is in the right place, a test puts a point 0.2 mm outside the expected face and measures the distance from this point to the part. It must be 0.2 mm, with an allowed error of 0.001 mm. These [settings]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L49-L51) hold both numbers. The 0.001 mm is about the calculated shape and says nothing about how exact the caliper is.

    ```python title="test_swivel_caster_25mm.py" linenums="49"
    --8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:49:51"
    ```

??? example "How the tests measure a distance"

    The tests measure with [two functions]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L73-L84). `assert_distance()` measures from a point to the nearest surface of a part and compares the result with the expected distance. `distance()` measures the smallest gap between the wheel and the fork's steel, or between the wheel and the axle.

    ```python title="test_swivel_caster_25mm.py" linenums="73"
    --8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:73:84"
    ```

??? example "All tests of the 25 mm caster"

    The table groups the 43 cases by the piece of the caster that they check.

    | Cases | What is checked | What must be true |
    |--:|:--|:--|
    | 9 | [The plate with its standoffs, holes and screws]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L86-L185) | The standoffs are as far apart as the readings say. The base's origin lies midway between them, on the line around which the fork turns. The holes go through the plate. The plate has the measured size, and its short sides are curved as in the design. |
    | 3 | [The bearing between the plate and the fork]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L187-L221) | With the wheel straight back, the steel of the fork doesn't touch the plate or the parts below it. |
    | 6 | [The wheel]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L223-L293) | The diameter and the height match the readings. The hub stands out on both sides, and the tread is slightly rounded. |
    | 7 | [The two arms of the fork and the bridge between them]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L295-L397) | The arms have the measured distance and thickness, and they [widen towards the top]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#fork-and-axle) as in the design. The bridge lies 0.75 mm above the tread. |
    | 1 | [The place of the axle]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L399-L404) | The axle lies [14.3 mm behind the line](#the-axle-is-too-far-back) around which the fork turns. |
    | 2 | [The two ends of the axle]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L406-L434) | One end is a dome with the measured diameter of 9.3 mm. The other one has the measured 7 mm and a hollow in the middle. Which end is on which side is [an estimate]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#fork-and-axle), and so are their shapes. |
    | 13 | [Dimensions that can't work]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L436-L529) | The generator stops with a message, for example when the fork is too narrow for the hub or the bridge touches the wheel. |
    | 2 | [The gaps around the wheel]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L531-L539) | The wheel touches neither the steel nor the axle, and [both gaps](#the-wheel-scrapes) have the size of the design. |

### The picture shows the wrong place

The [pictures of the parts](generators.md#write-the-files-and-check-them) are drawn from the same files, but a script puts the three pieces together. A wrong number there gives a picture of a caster that doesn't exist. The function [`caster_view()`]({{ component_models_src_url }}/scripts/render_parts.py#L62-L71) in the script `render_parts.py` names the three files and their places. A [`Placement`]({{ component_models_src_url }}/scripts/render_parts.py#L44-L48) without numbers lies at zero:

```python title="render_parts.py" linenums="62"
--8<-- "{{ component_models_src_raw }}/scripts/render_parts.py:62:71"
```

The [test]({{ component_models_src_url }}/tests/test_registrations.py#L40-L48) compares the names of the three files and their places in metres. The base and the fork have to be at zero, and the wheel on the axle, where the generator's parameters put it. The test doesn't look at the picture itself.

```python title="test_registrations.py" linenums="40"
--8<-- "{{ component_models_src_raw }}/tests/test_registrations.py:40:48"
```

??? example "The holes and the mounting plane in the picture of the origin"

    A [second test]({{ component_models_src_url }}/tests/test_registrations.py#L50-L60) compares the marked holes, the height and the direction of the mounting plane, and the labels with the same parameters.

    ```python title="test_registrations.py" linenums="50"
    --8<-- "{{ component_models_src_raw }}/tests/test_registrations.py:50:60"
    ```

## All test files

The package has **266 test cases** in 15 files. A method that two test classes inherit counts once for each class. In the files, the name of each test and the sentence below the name say what the case is about.

| Cases | Test file and what its cases check |
|--:|:--|
| 9 | [`test_board_parts.py`]({{ component_models_src_url }}/tests/test_board_parts.py): the connectors on the boards: the rows of contacts, the openings, a cut corner and wrong names of materials. |
| 39 | [`test_check_install.py`]({{ component_models_src_url }}/tests/test_check_install.py): the script that checks the [installed files](#ros-builds-is-everything-installed): missing and extra files, changed content, links that lead nowhere and files that can't be read. |
| 10 | [`test_check_meshes.py`]({{ component_models_src_url }}/tests/test_check_meshes.py): the comparison of [two meshes triangle by triangle](#mesh-checks-is-every-file-a-sound-mesh): rounding, missing and extra triangles, moved corners and flipped triangles. |
| 20 | [`test_collada_normals.py`]({{ component_models_src_url }}/tests/test_collada_normals.py): the lists of positions and normals in a COLLADA file, and the messages when they don't fit together. |
| 37 | [`test_dg01d_e_gearmotor.py`]({{ component_models_src_url }}/tests/test_dg01d_e_gearmotor.py): the gear motor: its housing, shaft and fittings, their materials, and dimensions that can't work. |
| 21 | [`test_generators_command.py`]({{ component_models_src_url }}/tests/test_generators_command.py): the command that writes the files: the choice of parts, [the check that changes nothing](#the-check-leaves-your-files-alone), temporary folders and the ways to start several processes. |
| 5 | [`test_gltf_colours.py`]({{ component_models_src_url }}/tests/test_gltf_colours.py): the conversion of the colours for glTF files. The opacity must stay the same. |
| 16 | [`test_jetson_nano.py`]({{ component_models_src_url }}/tests/test_jetson_nano.py): the Jetson Nano: the openings and contacts of its connectors, the module in its socket, and the places of the screws. |
| 10 | [`test_mesh_export.py`]({{ component_models_src_url }}/tests/test_mesh_export.py): the step from a solid to triangles: the order of the surfaces, the groups of triangles, the colours of the rails and errors in the choice of a material. |
| 6 | [`test_millimetre_checker.py`]({{ component_models_src_url }}/tests/test_millimetre_checker.py): the check of the [files in millimetres](#files-in-millimetres): the choice of files, missing or extra files and unknown names of parts. |
| 10 | [`test_port_depths.py`]({{ component_models_src_url }}/tests/test_port_depths.py): the sockets on the boards: how deep each opening is, and the shape of the tongue in the USB-C socket. |
| 7 | [`test_registrations.py`]({{ component_models_src_url }}/tests/test_registrations.py): whether every part has its pictures and its page, and whether the package's README links this page. The tests of [the caster's pictures](#the-picture-shows-the-wrong-place) are here too. |
| 2 | [`test_rplidar_a1.py`]({{ component_models_src_url }}/tests/test_rplidar_a1.py): the function of the A1 scanner that sorts solids by their material. It must keep both materials of a connector and reject a misspelled name. |
| 43 | [`test_swivel_caster_25mm.py`]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py): the [25 mm caster](#unit-tests-does-the-caster-have-the-right-size): the size and place of all its pieces, the gaps between them and dimensions that can't work. |
| 31 | [`test_tt_motor_wheel_65mm.py`]({{ component_models_src_url }}/tests/test_tt_motor_wheel_65mm.py): the drive wheel: the five bulges around its hub, the pins, which must not stand too close to the centre or too far out, and dimensions that can't work. In some cases, a piece of a bulge is cut away, and the generator must notice. |

??? example "How 17 test methods give 21 generator command cases"

    The generators work in several processes at once, and Python can start such a process in different ways. Two tests about the temporary folder have to pass for each way. Two more [classes]({{ component_models_src_url }}/tests/test_generators_command.py#L325-L357) therefore run these two tests again: `SpawnedPartProcessesTest` with the method `spawn` and `ForkserverPartProcessesTest` with the method `forkserver`. This adds four cases to the 17 tests in the file.

    ```python title="test_generators_command.py" linenums="325"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:325:357"
    ```
