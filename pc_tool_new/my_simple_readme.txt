lfota.py - command list (Windows cmd, run inside the pc_tool folder)
====================================================================

0. ONCE: install the library
   pip install cryptography

1. ONCE PER PROJECT: create the key pair
   python lfota.py keygen --out keys
     keys\signing_key.pem   PRIVATE key: keep on this PC only, back it up, never send it
     keys\public_key.pem    public key (for verify)
     keys\ota_public_key.h  copy into the DeviceA_OTA sketch folder
   WARNING: running keygen again makes a NEW key. Devices with the old ota_public_key.h
   then reject every package (SIGNATURE). In a new folder, COPY the old keys folder instead.

2. SIGN A RELEASE (change N = revision number in all 3 places)
   python lfota.py sign --key keys\signing_key.pem --slot-a slot_test_A.bin --slot-b slot_test_B.bin --hw-id 0x0001 --revision N --security-version 1 --out release_rN
     release_rN\fota_package_rN.bin   combined package (205,056 bytes)
     release_rN\fw_package.h          copy into the DeviceB_OTA sketch folder (overwrite)

3. CHECK A PACKAGE
   python lfota.py info release_rN\fota_package_rN.bin
   python lfota.py verify --pub keys\public_key.pem --hw-id 0x0001 --min-security 1 release_rN\fota_package_rN.bin

4. BAD TEST PACKAGES (from a good release; expected result on Device A)
   python lfota.py tamper --in release_rN\fota_package_rN.bin --mode unsigned   --out bad_unsigned.bin   (SIGNATURE)
   python lfota.py tamper --in release_rN\fota_package_rN.bin --mode manifest   --out bad_manifest.bin   (SIGNATURE)
   python lfota.py tamper --in release_rN\fota_package_rN.bin --mode padding    --out bad_padding.bin    (PADDING)
   python lfota.py tamper --in release_rN\fota_package_rN.bin --mode swap-slots --out bad_slot.bin       (EXEC_ADDRESS)
   python lfota.py tamper --in release_rN\fota_package_rN.bin --mode image      --out bad_image.bin      (IMAGE_HASH, after full download)
   Make the Device B header from any of them:
   python lfota.py export-header --in bad_unsigned.bin --note "TEST unsigned" --out bad_unsigned_fw_package.h
   Copy that .h into DeviceB_OTA, rename it to fw_package.h, upload Device B.
   NOTE: for bad_image use a revision Device A has NOT completed yet (e.g. a new N),
   otherwise Device A answers READY at once (same signed release already verified).

   Other rejections made with "sign" itself:
   --hw-id 0x0002            -> HARDWARE_ID
   --security-version 0      -> SECURITY_VERSION
   signed with another key   -> SIGNATURE

5. SELF-TEST OF THE TOOL
   python test_lfota.py      (must end: 30/30 checks passed)