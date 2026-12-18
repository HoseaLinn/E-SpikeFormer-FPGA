# Pre-Packed W10A3 Model Weights, Ground-Truth Labels & Verification Stimuli

- `stem_weight.bin`, `stem_bias.bin`, `conv_weight.bin`, `conv_bias.bin`, `tf_weight.bin`, `tf_bias.bin`, `bpc.bin`: Pre-packed W10A3 E-SpikeFormer model binaries (from [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3), SFA `{0, 1, 2, 3, 4}` `multi-spike` activations) staged to ZCU102 DDR4 (`0x1F040000..0x24D02678`).
- `labels.txt`: 50,000 ImageNet-1K validation ground-truth class indices (`0..999`), ordered by canonical WNID class index (`0..999`, 50 images per class).
- `imagenet_class_index.json`: Standard 1,000-class ImageNet WNID-to-index mapping used by `scripts/dataset/pack_imagenet_val.py` to order WNID subfolders (`val/<wnid>/*.JPEG`).
- `val_canonical_ids.txt`: 50,000 1-based `ILSVRC2012_val_XXXXXXXX` image numbers in the exact canonical sequence matching `labels.txt`, allowing `scripts/dataset/pack_imagenet_val.py` to automatically reorder flat `ILSVRC2012_img_val.tar` extractions and verify WNID subfolder alignment.
- `campaign10.bin` & `golden_logits_q6.bin`: 10-image golden input tensor (first 10 canonical ImageNet-1K validation images) and bit-exact Q6 output logits used by `run_vivado_fullchain_xsim.py`, board self-checks, and zero-dataset 10-image smoke tests (`python run_eth.py --images 10 --skip-power`).
- `campaign64_plus16.bin`: 80-image steady-state stimulus used by `steady_diag_v4_r6.elf` during TI INA226 7-rail PL power measurement.
