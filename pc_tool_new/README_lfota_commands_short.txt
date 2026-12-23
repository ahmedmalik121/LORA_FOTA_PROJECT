N = revision number (9, 10, ...)


INSTALL LIBRARY (ONCE)
pip install cryptography


GENERATE KEYS (FIRST TIME ONLY, NEVER AGAIN)
python lfota.py keygen --out keys


SIGN A NEW RELEASE
python lfota.py sign --key keys\signing_key.pem --slot-a slot_test_A.bin --slot-b slot_test_B.bin --hw-id 0x0001 --revision 7 --security-version 1 --out release_r7\correct_image


 


SHOW PACKAGE INFO
python lfota.py info release_rN\correct_image\fota_package_rN.bin


VERIFY PACKAGE
python lfota.py verify --pub keys\public_key.pem --hw-id 0x0001 --min-security 1 release_rN\correct_image\fota_package_rN.bin


BAD PACKAGE: UNSIGNED (SIGNATURE)
mkdir release_r7\bad_unsigned
python lfota.py tamper --in release_r7\correct_image\fota_package_r7.bin --mode unsigned --out release_r7\bad_unsigned\bad_unsigned.bin
python lfota.py export-header --in release_r7\bad_unsigned\bad_unsigned.bin --note "TEST unsigned" --out release_r7\bad_unsigned\fw_package.h



BAD PACKAGE: IMAGE CHANGED (IMAGE_HASH, USE A NEW N)
mkdir release_r7\bad_image
python lfota.py tamper --in release_r7\correct_image\fota_package_r7.bin --mode image --out release_r7\bad_image\bad_image.bin
python lfota.py export-header --in release_r7\bad_image\bad_image.bin --note "TEST image" --out release_r7\bad_image\fw_package.h


BAD PACKAGE: MANIFEST CHANGED (SIGNATURE)
mkdir release_rN\bad_manifest
python lfota.py tamper --in release_rN\correct_image\fota_package_rN.bin --mode manifest --out release_rN\bad_manifest\bad_manifest.bin
python lfota.py export-header --in release_rN\bad_manifest\bad_manifest.bin --note "TEST manifest" --out release_rN\bad_manifest\fw_package.h


BAD PACKAGE: PADDING CHANGED (PADDING)
mkdir release_rN\bad_padding
python lfota.py tamper --in release_rN\correct_image\fota_package_rN.bin --mode padding --out release_rN\bad_padding\bad_padding.bin
python lfota.py export-header --in release_rN\bad_padding\bad_padding.bin --note "TEST padding" --out release_rN\bad_padding\fw_package.h


BAD PACKAGE: SLOTS SWAPPED (EXEC_ADDRESS)
mkdir release_rN\bad_slot
python lfota.py tamper --in release_rN\correct_image\fota_package_rN.bin --mode swap-slots --out release_rN\bad_slot\bad_slot.bin
python lfota.py export-header --in release_rN\bad_slot\bad_slot.bin --note "TEST swap-slots" --out release_rN\bad_slot\fw_package.h




SELF-TEST OF THE TOOL
python test_lfota.py
