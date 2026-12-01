if __name__ == "__main__":
    # Imported here, not at the top: worker processes re-import this module,
    # and must not load Qt.
    from ins_sim.gui.main_window import main
    main()
